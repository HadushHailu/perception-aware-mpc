# Hidden grasp and motion-informed prediction diagnostic, v1

This is the first implementation step from the literature audit. It evaluates
position prediction before modifying MPC. No physical placement or collision
success claim can be drawn from it. Defaults and historical experiments retain
their known grasp and controllers.

## Frozen pilot choices

`configs/grasp_prediction_config.json` declares three paired grasp/sensor seeds
(101/201, 102/202, 103/203), the original trajectory and a 1.25-times-faster
trajectory (time scale 0.8), and five sensor conditions. These seeds were not
used in the earlier controller pilots. Both motions are evaluated without tuning;
this is a small diagnostic, not a trained-model/generalization study.

Each grasp displacement is sampled once from the declared zero-mean diagonal
Gaussian in hand coordinates. Reset changes the object's initial free pose and
the weld's relative translation together. The nominal path does not change with
that draw. This remains an ideal compliant MuJoCo weld, not a contact grasp or
slip model. Log the realized offset and weld deflection for evaluation. No trials
are discarded based on performance, contacts, visibility, or offset size.

Only the held portion through reference time 8.5 s is recorded. Release starts at
9 s and is excluded. Robot control is scripted and shared by all predictors.
No process force is applied in this diagnostic. The time scale applies to the
entire script, including its phase clock. All camera schedules use wall/simulated
seconds, not reference time. Physics runs at 2 ms; sensing/estimation at 50 ms.

## Compared models and information boundary

1. **Encoder prior:** object center equals measured gripper center, with zero
   grasp offset. This tests whether encoders alone identify the hidden position.
2. **World CV:** six-state position/velocity Kalman filter; continuous white
   acceleration with the declared power spectral density. It uses encoder FK
   only for the common reset prior. Future mean is p + h v.
3. **Grasp motion:** three-state filter for the unknown grasp displacement r,
   with a small random walk. Its mean is p_tool(q) + R_tool(q) r_hat.

Both filters start from the same transformed position prior. Their process models
differ deliberately; this is a model comparison, not an isolated mean-only
ablation. Neither learns process noise or adapts measurement scale in this first
test. Both use exactly the same timestamped synthetic poses, geometric public R
computed from the noisy observation, and fixed-lag capture-time replay. Hidden
degradation, dropouts, true offset, plant object poses and future measured joints
are never inputs to either filter. The gripper-frame measurement uses encoder FK
at **capture time**, not arrival time. Encoder/FK calibration uncertainty is only
represented by a declared position floor.

Future tool poses come from the known scripted joint-command schedule and FK.
Anchor planned motion at the current measured tool transform to carry current
servo lag forward. This does not use future measured joints or object truth.
Future command tracking is approximate; add a fixed 3 mm isotropic covariance
floor at positive horizons, independently to both filters. It is an assumption,
not calibrated coverage. Current estimates use the 0.5 mm encoder floor.

Nominal, 300 ms delay, 4x measurement standard deviation during [4,7) s, complete
camera dropout during [5,6.2) s, and their combination are evaluated. Synthetic
camera FoV still applies; no rendered image inference or occlusion is included.
Delay starts with an empty queue. Replay requires synchronized captures/ticks;
asynchronous cameras and jitter remain future work. Missing frames are never
filled from simulator truth.

## Measurements and artifacts

Report current and 0.1/0.3/0.6 s prediction RMSE, vector bias, 95% position-ellipsoid
coverage, and fraction within 10 mm. The 10 mm threshold is a localization
criterion, **not** the original target-footprint placement success test. Split
by scenario, motion, seed, capture age, and known evaluator-only noise/dropout
regime. Report every paired trial; three seeds do not establish superiority.
Use a common forecast window per horizon and do not cross release. Coverage is
conditional on the assumed tool forecast and position model; do not call it a
validated robot safety probability.

Save raw encoder poses, camera observations, evaluator-only plant truth,
per-origin forecasts/errors/covariances and aggregate summaries. Archive source
hashes, configurations, and this protocol before simulation. Refuse output reuse.

Reproduce from the repository root:

```bash
OPENBLAS_NUM_THREADS=1 python -m perception_mpc.experiments.compare_grasp_prediction
```

Next decision: inspect mean error, grasp deflection, and coverage before integrating
the model into MPC. Full placement experiments must then establish that vision
improves task outcomes over encoder-only control under the unknown grasp.
