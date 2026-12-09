# Fresh-seed manipulation study: preparation complete

The [version-1 protocol](COVARIANCE_MANIPULATION_STUDY_V1.md) is frozen before
fresh data collection. The source/config snapshot, explicit seeds, balanced
240-case ledger, execution wrapper and paired analysis implementation are
saved in [the preparation archive](../results/covariance_manipulation_study_v1/README.md).
There are **zero new robot episodes, zero new MPC calls and no evaluation
results** at this milestone.

| Item | Frozen value or verification |
| --- | --- |
| Independent seed pairs | 20 |
| Grasp seeds | 770000000–770000019 |
| Sensor seeds | 770000100–770000119 |
| Bootstrap seed | 880000101; 10,000 whole-block draws |
| Evaluation matrix | Four pipelines × three conditions × twenty pairs = 240 episodes |
| Method order | Rotated within each pair/condition; each method occupies each position five times per condition |
| Seed history | No overlapping recorded seed fields; 321 matching JSON/JSON.gz files inspected, including ignored outputs |
| Effective scene, faults, controller, estimator and motion model | Exactly equal to passed admission |
| Statistical windows and media selection | Fixed before data collection |
| Reliability-bin development data | 1,016 held-position updates from the twelve retired admission cases; no fresh data |
| Checks | 21 targeted tests pass |
| Available storage at preparation | 29,845,778,432 bytes; required estimate plus reserve 23,360,000,000 bytes |
| Earlier estimator/admission archives | Checksums and frozen sources verified unchanged |
| Fresh evaluation status | Prepared, unattempted |

The frozen receipt's SHA-256 is
`66797a411830cb2c0732bef63fcb95c3e96bc85fc1af47c496f662206b5909ed`.
The seed search concerns recorded seed-bearing fields; it cannot prove freshness
against implicit ranges or unrecorded/external runs. No prospective grasp
offset or camera-noise trajectory was previewed to choose seeds.

The statistical implementation retains uncertainty for an all-success result,
uses paired success counts, recomputes nonlinear RMSE inside block resamples,
and keeps partial-window exposure/denominators. Hypothetical in-memory fixtures
test those rules. Mocked execution tests check the 240-case budget, retention
of scientific failures, infrastructure stopping, and refusal of repeated runs.
They replace prospective random draws and run no robot physics. The earlier
controller parity check reuses retired stationary observations without MPC.

The scene and fault times remain unchanged despite admission's inactive
object/obstacle constraints and outage after passage exit. The paper's primary
calibration result remains the completed estimator study. The fresh robot
study supplies application evidence, including a possible null task effect.

Verify the saved preparation without execution:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.experiments.run_covariance_manipulation_study verify \
  --output outputs/covariance_manipulation_study_v1
```

The subsequent execution uses that same frozen directory, once:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.experiments.run_covariance_manipulation_study run \
  --output outputs/covariance_manipulation_study_v1
```

Only after all 240 cases are collected:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.analysis.analyze_covariance_manipulation \
  outputs/covariance_manipulation_study_v1
```

The original planning manifest is preserved as history. This immutable
version-1 receipt controls the new evaluation; no failed case may be replaced,
seed appended, scene retuned or source changed during execution.
