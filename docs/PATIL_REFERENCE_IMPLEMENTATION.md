# Patil belief-space MPC: implementation and validation record

**Historical first milestone.** See the
[geometry/MPC implementation and repair results](PATIL_RECONSTRUCTION_RESULTS.md)
for current status. The pending components and zero-episode count below describe
the earlier numerical-core milestone, not the later bounded reconstruction work.

**8 December 2026 — numerical components validated; complete controller and native
experiment pending.** This is an independent implementation from equations. No
author code was copied. It is not yet an admitted published comparator, an
original-task reproduction, or a Franka adaptation. No robot episodes were run.

The machine-readable [admission manifest](../configs/patil_2014_admission.json)
separates source-derived settings, unrecovered parameters, implementation
conventions and pending components. It supplements the
[comparator audit](INDEPENDENT_COMPARATOR_AUDIT.md); the preserved 800-case v1
schedule is still not approved for execution.

## Sources and artifact status

- [Author-hosted ICRA 2014 paper](https://rll.berkeley.edu/~sachin/papers/Patil-ICRA2014.pdf),
  especially Sections III–V, VI-B, Algorithm 1 and Fig. 9.
- [Matching mathematical appendix](https://rll.berkeley.edu/beliefopt/ICRA2014_appendix.pdf)
  derives the masked gain. Its bibliography refers to an earlier ISRR submission;
  use the ICRA equations as the implementation target.
- The [author publication list](https://rll.berkeley.edu/~sachin/) identifies the
  ICRA work separately from the WAFR covariance-free work.
- The nearby [project page](https://rll.berkeley.edu/beliefopt/) and linked
  [repository README](https://github.com/gkahn13/bsp) describe that WAFR work.
  Exact ICRA arm code, parameters, revision and license remain unverified.
  Repository subdirectory inspection was unavailable. No authors were contacted.

Primary text was inspected through the web tool. A direct local download failed
because shell DNS was unavailable; no local PDF hash or archived author artifact
is claimed. Missing parameters mean unrecovered in this audit, not proven absent
from every source.

## Equation-to-code map

The numerical implementation is
[`patil_belief.py`](../perception_mpc/benchmarks/patil_belief.py).

| Source component | Implemented entry point | Current scope |
| --- | --- | --- |
| Section III belief coordinates | `principal_covariance_root`, `pack_belief`, `unpack_belief` | Symmetric principal root, triangular entries stored by column; not a Cholesky factor |
| Eq. (3b), (10a), (11a) | `PlanarArmModel.predict` | Five-state fixed-camera or six-state rotating-camera integrator; static nominal object plus specified process noise |
| Eq. (10b), (11b) | `expected_observation` | Joint/camera angles and world-axis object offsets from the camera base |
| Eq. (3e), appendix (6e) | `masked_measurement_update` | Literal source gain and symmetric covariance subtraction using linear solves |
| Eq. (5) | `sensing_weight` | Stable sigmoid of negative signed distance; a noise relaxation, not arrival probability |
| Eq. (3), ML-observation assumption | `PlanarArmModel.forecast` | Calls a supplied visibility-distance function at the new candidate mean |
| Eq. (6a) | `masked_measurement_update(..., innovation=...)` | Binary actual measurement availability; absent channels cannot inject NaN or fabricated zero observations |
| Section V negative observation | `truncate_halfspace`, `condition_on_nondetection` | Full-state conditional moments, sequential Gaussian approximation, explicit acquisition-cause gate |
| Section V sensing-region updates | Pending | Arm occlusion, convex decomposition and local complement construction |
| Eq. (4), Algorithm 1 | Pending | Native cost/constraints, SQP, visibility homotopy, shrinking-horizon execution and warm starts |

The fixed camera has 5 state, 3 control and 20 packed belief coordinates. The
rotating variant has 6, 4 and 27. The source arm example uses 12 intervals and
a homotopy multiplier of 3. Replanning solves the remaining trajectory and applies
the first action; a constant rolling horizon would be an adaptation.

This reference jointly plans motion and Gaussian belief under maximum-likelihood
future observations. It does not implement our separate optimized future-feedback
gain mechanism. Its native model does not supply our delayed-camera extension or
probabilistic obstacle-avoidance evaluation. Those differences must stay visible
in the future common-task comparison.

## Mathematical validation completed

[`test_patil_belief.py`](../tests/test_patil_belief.py) contains 14 component tests.
All numbers are synthetic mathematical fixtures, not reconstructed experiment
settings. Tests use independently expressed oracles:

- Information-form Gaussian conditioning checks relaxed covariance with dense
  measurement Jacobians and correlated noise at positive visibility weights.
- Deleting independent absent observation rows checks binary partial updates;
  all-absent data gives prediction only.
- A scalar example distinguishes inverse-squared noise scaling from a Bernoulli
  mixture correction.
- Finite differences check both native models' state/control/observation
  Jacobians. Principal-root tests include correlated and singular covariances.
- Numerical quadrature checks truncated moments, including a standardized
  threshold of −40; a correlated example checks cross-covariance effects.
- A synthetic camera-angle boundary verifies that candidate actions change
  predicted covariance. This is not the native arm's occlusion geometry.
- Event checks verify that a completed informative non-detection can condition
  the belief; camera outage, packet loss and unknown cause cannot.

Run from the repository root:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m unittest discover \
  -s tests -p 'test_patil_belief.py' -v
```

The [validation report](../results/patil_belief_core_v1/validation.json) records
the test result, runtime versions and source hashes. It contains no manipulation
success rates or comparative runtime measurements.

## Numerical and observation assumptions

No positive variance floor or jitter is added. Principal-root construction clips
only negative eigenvalues within a relative roundoff tolerance; invalid matrices
are rejected. Measurement noise covariance must be positive definite in this
core. Extreme-tail truncation that loses numerical precision raises an error.
Sequential halfspace moment matching is generally order-dependent and is not
exact multivariate conditioning on a nonconvex sensing complement.

The gain implements the source equation literally. Equivalence to deleting
partially missing measurement rows is validated for independent channel noise;
it must not be assumed for arbitrary correlated noise. The native noise factors
remain unrecovered. Resolve that model before admitting an execution estimator.

Exactly on a visibility boundary, the relaxed weight is 0.5 at every slope.
The future outer loop needs explicit nonconvergence/budget handling; increasing
the slope alone cannot establish binary agreement there.

A geometric non-detection means a sensing attempt completed under a reliable
detection model. The event must come from acquisition metadata and a declared
likelihood assumption. An absent camera packet cannot establish that an object
lies outside the visible region. Mixed or unknown causes need their own
likelihood model. The implemented gate is a proposed fault-extension convention,
not an original random-dropout experiment in the source paper.

## What remains before comparison

The manifest leaves numerical geometry, camera field of view, initial beliefs,
noise factors, physical time step, cost matrices, limits, initialization and SQP
stopping settings unresolved. There is no executable native experiment config.
The tests' convenient numeric values must not become source-derived settings.

The next bounded milestone is to declare and freeze any necessary reconstruction
choices, then implement the original arm visibility geometry and SQP/homotopy
controller. Validate native qualitative behavior and the actual objective before
building a Franka adapter. Do not assign the paper's mobile point-robot trial
counts or success rates to its arm examples. Native arm repeat counts and raw
trajectories remain unrecovered, so exact statistical replication is not claimed.

Admission requires both numerical validation and native controller/task behavior.
Only the first component milestone has been completed here. The external
Gaussian CC-MPC selection gap also remains open.
