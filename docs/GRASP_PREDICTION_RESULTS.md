# Hidden-grasp prediction pilot, v1

The motion-informed position model reduced mean prediction error in this pilot.
Its future covariance is too small, especially at 600 ms. This supports continuing
with motion-informed prediction; it does not establish safe MPC or better placement.

Six held-object plant trajectories used three new grasp seeds and two scripted
motion speeds. Five camera conditions were replayed per trajectory: 30 sensing
trials, with identical observations supplied to each model. Settings were fixed
in the [protocol](GRASP_PREDICTION_SPEC.md) before execution. All trials were kept.
The world-CV comparator is a new position-only filter with fixed geometric R,
not a reproduction of the existing 12-state adaptive pose filter. Both process
models and state dimensions differ, so this is not a mean-only ablation or a
comparison against a tuned best-possible CV baseline.

## Position errors

Pooled RMSE in millimeters; pooling weights frames, not independent trials.
The faster trajectory contains fewer frames. Horizons use common valid origins
within each trial and never cross release.

| Camera condition | Current CV | Current motion-informed | 300 ms CV | 300 ms motion-informed | 600 ms CV | 600 ms motion-informed |
|---|---:|---:|---:|---:|---:|---:|
| Nominal | 5.05 | 1.39 | 29.22 | 6.74 | 61.09 | 12.05 |
| 300 ms delay | 29.08 | 5.07 | 60.04 | 8.31 | 98.83 | 13.08 |
| 4x noise | 12.82 | 3.18 | 70.69 | 7.38 | 133.50 | 12.50 |
| 1.2 s dropout | 39.69 | 1.41 | 64.93 | 6.74 | 98.64 | 12.05 |
| Delay + noise + dropout | 185.13 | 5.80 | 253.95 | 8.80 | 309.69 | 13.44 |

The motion-informed model had lower 300 ms RMSE in every paired seed/motion/
condition comparison (30/30). These comparisons reuse six underlying trajectories
and three seed pairs; they are not 30 independent demonstrations of superiority.
The model uses the known future command schedule, while CV extrapolates estimated
velocity. This structural advantage is the intended mechanism being tested.

The encoder-prior baseline had 24.31 mm current RMSE. None of its current estimates
met the declared 10 mm localization criterion for these three grasp draws.
Nominal motion-informed current estimates all met it; delay and combined trials
met it on 96.1% and 95.9% of frames respectively, including initial camera latency.
This shows that vision identifies a hidden offset in this setup. It does not
establish a placement advantage over an encoder-only control policy.

## Covariance limitation

| Camera condition | Motion-informed current 95% coverage | At 300 ms | At 600 ms |
|---|---:|---:|---:|
| Nominal | 100.0% | 84.6% | 35.6% |
| Delay | 100.0% | 85.2% | 37.0% |
| Noise | 68.2% | 79.6% | 33.0% |
| Dropout | 100.0% | 84.8% | 35.8% |
| Combined | 76.4% | 81.8% | 35.0% |

Coverage below 95% means the nominal ellipsoid misses too many realized errors.
The fixed 3 mm future-motion floor does not cover command tracking mismatch.
The fixed-R filters also do not model the hidden 4x noise increase. High CV
coverage often accompanies very broad covariance and large mean errors; it
does not imply accurate prediction. No covariance floor was tuned after seeing
these results. Raw errors, vector bias, per-seed/motion summaries and age/regime
breakdowns are retained for the next calibration step.

## Reset, timestamps, and validation

The unknown sampled displacement remained physically present. Maximum compliant
weld deflections were 2.19, 1.84 and 0.84 mm for seeds 101, 102 and 103 respectively;
RMS deflection was at most 0.82 mm across both speeds. This is still an ideal weld,
not evidence of robust real grasp contacts or slip estimation.

All delivered measurements passed replay timestamp checks, with no old, duplicate,
or invalid measurements rejected. The full 49-test suite passed, including five
new checks for reset isolation, capture-time conversion under rotation/delay,
covariance propagation, causal future-motion inputs, and accelerated forecasts.
The existing nominal transport repeatability/success check still passes.

Frozen [report](../results/uncertain_grasp_prediction_v1/report.json),
[manifest](../results/uncertain_grasp_prediction_v1/manifest.json), and source
snapshot are retained under `results/uncertain_grasp_prediction_v1/`. Full local
observations, plant arrays and per-origin predictions are under
`outputs/runs/uncertain_grasp_prediction_v1/`. The runner refuses output reuse.

Next, model or calibrate future command-tracking error on separate motion data,
then validate its covariance on untouched trials. Only after that should the
motion-informed estimator and hidden-grasp task be integrated into closed-loop
MPC and evaluated for placement, collisions, feasibility, and runtime.
