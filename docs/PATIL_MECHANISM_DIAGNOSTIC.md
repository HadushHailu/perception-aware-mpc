# Patil reconstruction: convergence diagnosis and sensing mechanism

Follow-up: [implemented numerical safeguards and saved-problem replay](PATIL_SOLVER_SAFEGUARDS.md).
The stopping rule and bounded boundary-step safeguards are now implemented;
42 tests pass. The new replay still stalls and remains rejected.

**8 December 2026.** The saved rotating-camera failure is exactly reproducible.
Small-scale derivative checks pass, but visibility-related model disagreement
and an insufficient convergence rule remain. The scripted informative-negative
observation check passes, including its camera-dropout counterfactual.
**The controller has not been repaired or admitted as a published comparator.**

The [protocol](../configs/patil_mechanism_diagnostic_v1.json) was frozen before
execution. It permits one replay of the saved planning problem, finite numerical
probes, and a deterministic paired sensor fixture. No new robot episodes or
commands were applied. The controller and base settings match the earlier
closed-loop archive by SHA-256. No iteration or wall limits were increased.

## Saved rotating-camera planning problem

Input is the rejected second plan from the
[previous validation](PATIL_CLOSED_LOOP_VALIDATION.md), with its saved prior,
covariance and 11-interval warm start. The one diagnostic replay returned the
same `inner_iteration_limit` status and **identical controls (maximum difference
0)**. Instrumentation retained QP inputs and solutions without changing the
optimizer calculations. The failure remains preserved in the earlier archive.

At visibility slope 27, 31 trials were accepted and nine rejected. The objective
decreased from 0.2745229915 to 0.2740984158, but neither configured convergence
test was met at iteration 40. The final candidate is feasible. The curvature
matrices stayed positive definite; their smallest eigenvalue over this stage
was 0.0026004, and largest condition number was about 20,849. This does not point
to an infeasible trajectory or a failed QP backend as the immediate stop reason.

Whole-rollout central differences at the final candidate give:

| Control perturbation (rad/s) | Maximum objective-gradient discrepancy | Maximum constraint-Jacobian discrepancy |
| --- | --- | --- |
| 1e-4 | 1.54e-3 | 1.54e-11 |
| 1e-5 | 1.10e-11 | 3.49e-11 |
| 1e-6 | 5.26e-11 | 2.57e-10 |

The final objective gradient agrees at small scales; the larger-scale mismatch
also occurs at the penultimate QP input. Geometry probes show large one-sided
distance-slope changes at 1e-4 rad at predicted states 2, 5 and 8, which disappear
at the smaller probe scales. These observations are consistent with nearby
changes in the visible region's boundary features. They do not establish that
every derivative at every iterate is correct or that this is the only cause.
The minimum absolute visibility distance is 22.36 mm: a signed-distance function
can have boundary-feature changes even when the object mean is away from its
zero level set. Sigmoid relaxation alone does not make arbitrary geometry smooth.

The rejected penultimate trial reduced the objective by only 2.82e-9 at the full
step, while its half-step would have reduced it by 3.04e-7. Both are feasible.
This finite line probe helps explain a poor actual/predicted ratio locally; it
is diagnostic evidence, not a separately accepted replacement trajectory.

## A separate stopping-rule weakness

The recorded stages at slopes 1, 3 and 9 were labelled `converged` solely because
their step infinity norms fell below 1e-4 rad/s. In all three cases, the step
equalled the trust radius: 3.86e-5, 8.69e-5 and 3.05e-5 rad/s. Their predicted
reductions were still above the 1e-7 improvement tolerance.

A small step forced by a small trust region is insufficient evidence of
stationarity. Postprocessing the captured QPs, excluding artificial trust bounds,
gives local smooth-gradient KKT residuals of 0.00211, 0.01274 and 0.01549 at those
stage endpoints (physical active-row tolerance 1e-7). Near nonsmooth geometry,
these are **not certificates of nonsmooth nonstationarity**. They nevertheless
show that the existing `converged` flag does not carry a validated stationarity
certificate. The slope-27 iteration-limit rejection itself remains correct.

The numerical derivative propagation has not been changed. Raising the iteration
cap, relaxing tolerances or accepting the final feasible candidate would not
address this stopping-rule weakness.

## Paired acquisition-to-posterior check

The estimated object starts at the centroid of the largest visible triangle.
The evaluator places the true object 20 mm beyond an exterior witness along the
mean-to-witness ray. In this fixture the object is outside the camera frustum;
this is a sensing-mechanism fixture, not an arm-reaching or placement task.
The sensor emits zero-noise encoder readings and missing object channels. Two
conditions use exactly the same public prior and numeric observation payload:

| Acquisition metadata | Geometric constraints applied | Object mean shift | Object covariance trace |
| --- | --- | --- | --- |
| Completed frame, no detection | 17 | 482.68 mm | 0.0288 → 0.0151303 m² |
| Camera dropout | 0 | 0 mm | 0.0288 → 0.0288 m² |

The estimator never receives the hidden object position. A completed reliable
negative frame conditions the belief on the estimated local sensing complement.
A missing acquisition carries no geometric information, so the object mean and
covariance stay unchanged in this static-object model. Encoder covariance still
updates. Packet loss and unknown-cause behavior are also covered by regression
tests, without adding robot episodes.

An independent information-form encoder update and SciPy scalar truncated-normal
moments reproduce the sequential update: maximum mean error 7.78e-16 and covariance
error 2.85e-16. All covariance symmetry and PSD checks pass. Metadata checks reject
an absent acquisition labelled geometric non-detection, a detection in an absent
acquisition, and fabricated numeric values in missing object channels.

The 17-halfspace sequential Gaussian approximation is order dependent; this is
not exact conditioning on the full nonconvex invisible region. The unusually
large mean shift comes from this deliberately inconsistent prior/hidden scene.
It is not a placement improvement, calibrated uncertainty reduction or an
empirical robustness result. Neither saved closed-loop trajectory has exercised
this informative branch yet.

![Saved solver diagnosis and paired acquisition mechanism](../results/patil_mechanism_diagnostic_v1/diagnostic_and_sensing.png)

The contours are model Gaussian 95% contours, not empirical coverage estimates.
They may overlap the visible region after moment matching. The hidden object and
green visibility drawing are evaluator views only.

## Evidence and next implementation step

There are **35 passing targeted tests**, including four new acquisition-to-
posterior regressions. The [archive](../results/patil_mechanism_diagnostic_v1/)
contains the single replay, QP captures, finite-difference probes, trust-region
audit, sensor check, plot, input/source snapshots and SHA-256 manifest.
Cumulative robot counts remain four attempted episodes, one completed episode
and 13 applied control steps. This diagnostic adds one planner-only replay;
the two earlier initial-plan replays remain separately recorded.

The next controller change should separate trust-region stagnation from
convergence and handle the observed boundary-feature changes. First validate its
stopping semantics on a known objective and replay this one saved problem with
unchanged limits. Retain any failure. Do not launch another robot episode until
that bounded numerical check passes. No parameter tuning or controller repair
was included in this diagnostic protocol.

Source fidelity and native behavior review remain open before Franka transfer.
Exact author parameters are unrecovered, and the independent published Gaussian
CC-MPC role remains unfilled. No comparative study or superiority claim is admitted.

Reproduce diagnostics in fresh output directories:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.analysis.diagnose_patil_validation \
  --output outputs/runs/patil_mechanism_diagnostic_v1
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.analysis.audit_patil_trust_region \
  --run outputs/runs/patil_mechanism_diagnostic_v1
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.experiments.validate_patil_nondetection \
  --output outputs/runs/patil_nondetection_mechanism_v1
MPLCONFIGDIR=/tmp/patil-diagnostic-mpl python3 \
  -m perception_mpc.analysis.plot_patil_diagnostic \
  --run outputs/runs/patil_mechanism_diagnostic_v1 \
  --sensor outputs/runs/patil_nondetection_mechanism_v1 \
  --output outputs/runs/patil_mechanism_diagnostic_v1/diagnostic_and_sensing.png
```
