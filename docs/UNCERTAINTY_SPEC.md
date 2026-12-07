# Dynamic uncertainty: implemented diagnostic stage

## Research alignment

The research target is an extension of PAS-MPC through online uncertainty
identification, action-dependent future uncertainty, and coupled estimator/control
propagation. This module implements and tests building blocks. It is not a
reproduction of PAS-MPC, nor an integrated perception-aware stochastic controller.
PAS-MPC's full equations, assumptions, and experimental protocol have not yet
been obtained and must be checked before making comparative novelty claims.

The existing transport experiment remains useful for infrastructure validation.
Its ideal known grasp makes object pose largely recoverable from encoders, so it
cannot alone demonstrate the value of perception-aware control. A meaningful
closed-loop experiment needs an independently uncertain target, unknown grasp
transform, or another genuinely partially observed manipulation state.

## Sensor and disturbances

`PoseSensor` generates camera-frame position and orientation observations from
MuJoCo truth. This is a synthetic pose-detector surrogate, not inference from
rendered RGB-D images. Cameras are the wrist camera and the existing overview
camera (used as an external sensing view in this diagnostic).
The wrist optical axis is tilted 12 degrees toward the gripper center to keep
a held object within its horizontal field of view. This is an approximate mount
design, not a measured calibration or an occlusion guarantee.

Noise variance depends on distance, camera speed, and image-edge geometry. A
hidden multiplier changes noise standard deviation by 4× from 4–7 seconds. Both
cameras drop observations from 5–5.6 seconds. Geometric field-of-view tests also
remove observations; occlusion and camera cross-correlation are not modeled.
Independent Gaussian camera perturbations are deliberately a simplifying assumption.

The plant receives random world-frame force disturbances on the held object,
constant over each control interval, with 2 N standard deviation per axis during
3–8 seconds. The force seed is fixed across all sensor-seed trials. These forces
are transmitted through the ideal grasp to the robot; they are not equivalent
to a known additive state-process covariance. The assumed filter Q is approximate.

Hidden force/noise regimes are retained only in the generator and evaluator.
`PoseObservation` supplies a noisy pose, camera extrinsics, field of view, and
camera speed; it never includes true covariance, object truth, or regime labels.
Camera extrinsics are assumed known from calibration and encoders. A real setup
will need calibration uncertainty and image-derived measurement quality.

## Estimator

`PoseFilter` maintains world position/velocity, a rotation matrix, angular velocity,
and a 12×12 error covariance. Orientation corrections use left SO(3) tangent
errors, avoiding Euler-angle wrapping. This is not a full invariant SE(3) EKF or
an implementation of the paper's Lie-group estimator. Orientation covariance is
recentered after correction. Q assumes independent constant acceleration samples
per prediction interval; changing the interval changes that discrete noise model.

Three modes replay identical observations:

- `fixed`: freeze each camera's covariance at initialization geometry.
- `adaptive`: retain that geometric shape and adapt position/rotation variance
  scales from innovation covariance matching.
- `predictive`: recompute geometry-conditioned covariance from the current belief
  and adapt residual scales. The same shape function can evaluate future candidate
  camera poses, but it is not yet optimized over actions in the controller.

Process Q is held fixed. The implementation does not claim to identify Q and R
jointly from instantaneous innovations. Adaptation can confuse physical model
mismatch with measurement noise; that limitation must be evaluated, not hidden.

## Estimation, forecasting, and tracking

Estimation metrics include pose/position RMSE, NEES, innovation NIS, and 95%
ellipsoid coverage. Coverage uses chi-square thresholds with the corresponding
dimension. These are Gaussian/local-model diagnostics, not proof of a calibrated
posterior. Consecutive samples are correlated and are not independent trials.

`forecasts.csv` evaluates open-loop constant-velocity position forecasts at 0.1,
0.3, and 0.6 seconds, without injecting future observations or regime labels.
It measures physical-state prediction error, not future closed-loop tracking
error. Future truths are used only to score predictions after they are formed.

Separately, `augmented_covariance_step` and `forecast_output_feedback` implement
a linearized covariance recursion for `[tracking error; estimation error]` under
`u = u_nominal - K*(x_hat-x_nominal)`. They retain cross covariance and shared
process-noise terms. Future candidate-dependent Q/R sequences can be supplied;
anticipated missing observations use zero measurement gain. This recursion is
verified against Monte Carlo samples but is not yet connected to MuJoCo NMPC.
Its gain/model assumptions will need to match the actual controller before use
for constraint tightening. Estimator covariance must not simply replace tracking
covariance in chance constraints.

`forecast_candidate_path` connects planned camera geometry to that recursion in
a 3D random-walk position-feedback surrogate. It predicts covariance for candidate
viewpoints, combines independent visible views, and retains tracking/estimation
cross covariance. A test verifies that informative candidate viewpoints reduce
future tracking covariance after the feedback delay. This is a reusable prediction
primitive, not yet a manipulation-controller objective or a validated plant model.

## Reproduce

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python uncertainty_experiment.py --seeds 3
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m unittest -v test_uncertainty test_nmpc test_experiment
```

Outputs under `outputs/uncertainty` include saved noisy camera observations by seed,
truth exclusively for evaluation, time-resolved estimation metrics, horizon
forecasts, per-seed summaries, and configuration snapshots. Different methods
share the physical rollout and exact observations. Independent sensor seeds are
not independent physical scenarios. This is a diagnostic pilot, not a final
sample size or a paper-ready effectiveness study.

## Next integration work

1. Establish PAS-MPC's equations and document the baseline fidelity.
2. Define a genuinely partially observed task; retain this benchmark for debugging.
3. Feed the belief into control and differentiate future covariance through
   candidate sensing geometry and the actual feedback model.
4. Add chance constraints using tracking covariance, with explicit risk accounting.
5. Evaluate predictable geometry changes separately from unexpected regime changes,
   process mismatch, and dropout; include ablations and held-out scenarios.
