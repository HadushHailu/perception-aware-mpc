# Shared paired-camera measurement-noise adaptation

The current simulator supplies independent wrist and overview pose observations.
The estimator now optionally learns a shared scalar multiplier s of their public
measurement covariance shapes. It uses synchronized camera disagreement, not
simulator truth, NEES, hidden degradation schedules or future observations.
Default archived configurations remain fixed-noise unless enabled explicitly.

For two same-capture measurements z1,z2 with independent zero-mean errors and
nominal covariances R1,R2, their difference d=z1-z2 cancels the unknown position.
Under a common variance multiplier, E[dd^T]=s(R1+R2), hence the scalar sample
s_hat=d^T(R1+R2)^(-1)d/3 has expectation s. The rate-0.2 exponentially weighted
estimate is clipped to [1,100], applied to both measurements before their Joseph
updates, and logged once per paired capture. The floor prevents reducing noise
below the declared nominal model; these are variance multipliers, not standard
deviations. The settings were fixed before closed-loop validation.

This is a limited covariance-matching adaptation, not a novel filter or exact
Bayesian noise posterior. Related redundant-measurement-difference adaptation is
discussed in [Ge et al., Sensors 2019](https://doi.org/10.3390/s19061371).
Here only a common scalar is identified; no process covariance is learned.
Common camera bias, correlated errors, camera-specific independent changes,
image-detector errors and a single-camera-only setup are outside that model.

`FixedLagPoseEstimator` processes a capture batch as a unit. Its rollback/base
snapshot includes the learned scale and adaptation history, so delayed or
out-of-order deliveries are replayed in capture order without double-counting.
A missing or single-camera batch retains the previous noise scale; ordinary
state/process prediction still proceeds. New synchronized pairs resume learning.
The gripper-frame and world filters use the same rule. Orthogonal capture-frame
conversion leaves the scale statistic invariant.

The Gaussian and joint planners use the same current estimator. Initial belief
covariance comes from it. Additionally, future camera precision in the shared
belief model is divided by the current learned variance scale, held constant as
a public estimate of future sensing quality. The frozen Gaussian forecast uses
that same model before being frozen; joint candidate captures use it inside the
solve. Deterministic MPC keeps the shared mean estimator and omits predictive
uncertainty as before. No future noise/dropout schedule is supplied to planning.

The same observations are used to estimate noise and update state. The resulting
Gaussian posterior covariance is approximate; adaptation lag and finite-sample
uncertainty remain. A better empirical NEES or coverage is not a calibrated
collision-probability guarantee. Freeze/decay during missing data follows actual
information availability; there is no ground-truth-driven covariance inflation.

## Admission and evaluation

1. Unit checks: state-error cancellation, rotation invariance, delayed/on-time
   equivalence, no duplicate learning, missing/single-camera holds, positive
   covariance, scaled future information, and frozen/joint anchor parity.
2. Paired Monte Carlo with 300 independent grasp random walks, nominal cameras,
   hidden 4x standard-deviation increase during [4,7) s and dropout [5,6.2) s.
   Fixed and adaptive filters receive the same streams. Truth is scored only.
   Engineering admission requires a >=40% noisy-window mean NEES reduction and
   empirical 95% ellipsoid coverage above 85%; this is not a calibration certificate.
3. Estimator-only replay of retired combined-fault recordings from seeds
   73001/73002: the fixed filter must reproduce archived NEES to 1e-7. Adaptive
   replay is a matched-observation diagnostic, not new closed-loop evidence.
4. Freeze settings, then run all three adaptive controllers on checked new seed
   pairs with the same offline common-model protocol and one-second retired gates.
5. A fixed-noise frozen-Gaussian control batch uses those same new seed pairs,
   scenarios and all other settings to isolate the closed-loop estimator change.
   These paired outcomes are separate from the estimator-only replay and MC.

The physical study remains three-step/300 ms horizon, 100 ms configured period,
180 mm passage and offline physics. A 300 ms combined delay still prevents new
future captures arriving inside that horizon. No new information-choice or
published-reference comparison is claimed here. All successes, rejections,
contacts, timeouts and fault-window completion diagnostics are retained.

```bash
# Existing optional MuJoCo/CasADi runtime, one thread, fresh output directories.
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.experiments.compare_common_model \
  --settings configs/adaptive_noise_pilot_config.json \
  --output outputs/runs/adaptive_noise_pilot_v1
```
