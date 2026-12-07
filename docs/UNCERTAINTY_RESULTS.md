# Dynamic uncertainty diagnostic pilot

The disturbed scripted MuJoCo rollout was replayed with sensor seeds 7, 8, and 9.
All methods received exactly the same observations. Physical force seed 91 was
shared across trials. Both cameras provided observations in 670 of 700 frames;
30 frames were excluded by the scheduled simultaneous dropout. This is geometric
availability only, not verification of visibility through rendered occlusions.

Mean per-seed metrics during the hidden 4× sensing-noise standard deviation change:

| Estimator | Degraded position RMSE | Degraded pose coverage at nominal 95% |
|---|---:|---:|
| Fixed covariance | 15.01 mm | 6.2% |
| Online covariance-scale adaptation | 14.93 mm | 92.4% |
| Geometry-conditioned adaptation | 14.81 mm | 92.0% |

Adaptation substantially improves the reported uncertainty coverage in this pilot,
but the improvement in position RMSE is small. The geometry-conditioned variant
does not establish an advantage over adaptation alone. None of these numbers is
a PAS-MPC comparison or a closed-loop control improvement. The target 95% coverage
is not fully achieved during degradation, and these correlated time samples must
not be treated as independent Bernoulli trials.

Implementation validation includes 14 passing checks across the experiment, NMPC,
and uncertainty suites. New checks cover SO(3) wrapping and propagation derivatives,
dropout uncertainty growth, sensor repeatability, hidden-setting exclusion,
candidate viewpoint dependence, and augmented covariance agreement with 100,000
Monte Carlo samples. Those samples verify a specified linear covariance equation,
not the manipulation system or a paper-level probabilistic guarantee.

Saved observations, trajectories, per-frame metrics, configuration snapshots, and
per-seed summaries are under `outputs/uncertainty`. `UNCERTAINTY_SPEC.md` records the
model limitations and remaining baseline/controller integration work.
