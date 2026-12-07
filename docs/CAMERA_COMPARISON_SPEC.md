# Controlled comparison: camera noise and dropout

## Question and methods

How do visual deterministic MPC, fixed-uncertainty MPC, and online-adaptive
uncertainty MPC respond to increased measurement noise and missing images?

- `visual-nmpc` uses the fixed-noise pose estimator's mean in tracking and obstacle
  constraints, with no covariance clearance. This is a new visual baseline.
- `belief-fixed` uses that same estimator design plus covariance-based clearance.
- `belief-adaptive` adapts measurement scales and uses covariance-based clearance.

This isolates fixed versus adaptive handling more directly than comparing only
with encoder MPC. `nmpc` is retained as an encoder-only reference, which does not
depend on camera data under this task's known ideal grasp assumption. It is run
once per force seed, not repeatedly as if sensor regimes affected it.

None of these methods is a reproduced PAS-MPC implementation. Geometry-conditioned
belief MPC remains available, but is excluded from this initial controlled matrix
to isolate sensing failures and covariance adaptation.

## Frozen pilot protocol

Four sensing conditions:

| Condition | Measurement standard deviation, 4–7 s | Both-camera outage |
|---|---:|---|
| Nominal sensing | Base geometric noise | None |
| Noise only | 6× base | None |
| Dropout only | Base geometric noise | 5–6.2 s |
| Combined | 6× base | 5–6.2 s |

Base translation noise is 3 mm standard deviation before geometric scaling; base
orientation noise is 0.025 rad. The 6× change is a standard-deviation multiplier
(36× variance). The dropout means missing pose observations, not images replaced
with zeros or truth-filled measurements. Both cameras fail together in this pilot.

The same 14-second manipulation task, costs, horizon, solver tolerances, and scene
are used in every cell. Three sensor seeds (7,8,9) are paired with three force seeds
(91,92,93). Every method/condition pair shares its seed's force sequence and standard
noise draws. Actual observations differ when trajectories/viewpoints diverge.

The common control/sensor period is **100 ms (10 Hz)**. Physics remains 500 Hz;
prediction is six 100 ms intervals. This is a separate protocol from the earlier
50 Hz pilot; do not pool their errors or deadline results. The rate is selected
before collecting this matrix to make repeated offline comparison tractable, and
all methods use it. There are 36 visual-policy episodes plus 3 encoder references.
Forces have 2 N standard deviation per axis, held over the control interval during
3–8 seconds. Their sampling period differs from the earlier 50 Hz pilot too.

## Outcomes and preservation

Physical task success requires completion, placement, and no disallowed collision.
The stricter `success` additionally requires zero failed optimizer updates. Both
are reported. Mean placement error includes completed failed-policy episodes;
it must not be interpreted as success. Numerical failures remain in trial counts
and have missing placement error rather than a fabricated zero.

Metrics include placement error, collisions, failed solves, estimation RMSE,
degraded-phase RMSE (4–7 s), position coverage, margin growth, and compute time.
Time samples are correlated. With only three seeds, this is a diagnostic pilot;
sample standard deviation is not a confidence interval or evidence of statistical
significance. The nominal rollout's large clearances and ideal grasp may prevent
these stresses from producing a meaningful manipulation-performance advantage.

Each episode saves its configurations, trajectories, belief estimates, and solver
logs. A manifest freezes source hashes and study settings. Completed episodes can
be resumed only under that manifest. Numerical failures receive a failure result
and traceback, are included in the denominator, and are not silently omitted.

## Run

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python compare_camera_failures.py
OPENBLAS_NUM_THREADS=1 .venv/bin/python analyze_camera_tracking.py
python3 plot_camera_failures.py
```

The default output is `outputs/camera_failure_study`; `--output` selects another
study directory. `summary.csv` and `summary.json` aggregate by method/condition.
`runs.csv` and `runs.json` retain individual outcomes. Plots require matplotlib.
For shorter independent checks, use `--seeds 7`, `--scenarios noise_and_dropout`,
and a different output directory. Do not change the default study mid-run.

An additional postprocessing analysis measures true held-object tracking against
the common scripted reference at each timestamp, using the known robot model only
in the evaluator. It covers the full held phase, 4–7 s stress interval, and 5–6.2 s
outage window for every method/condition. This metric was added after observing
the first dropout runs; it is explicitly marked `posthoc` and is exploratory.
Final placement can recover after a large temporary excursion, so both are useful.
No controller parameters or primary outcomes are changed by this analysis.

Interpretations remain subject to the predictor, frozen-covariance, partial-collision,
and synthetic-sensing limitations documented in `BELIEF_MPC_SPEC.md`.
