# Shared Franka comparison with published output-feedback SMPC

The completed version-2 pilot compares our current directional MPC with a
regularized adaptation of [Messerer, Baumgaertner and Diehl's output-feedback
SMPC](https://github.com/fmesserer/ofsmpc) on our Franka manipulation task.
Both completed all four of their trials without recorded collisions or rejected
solves. Our mean logged optimizer time was about **28.5 times lower** in this
implementation. This supports a computation advantage in this small pilot;
it does not establish general superiority over state-of-the-art methods.

## Matched experiment

- Same Panda/MuJoCo plant, unknown welded translational grasp, object, table,
  goal, two synthetic pose cameras and 180 mm passage.
- Same nominal trajectory, 0.6-second horizon, 0.1-second control period,
  velocity limits, current estimator, observation-pause wrapper and release
  continuation. Ground truth is evaluator-only.
- Two fresh paired grasp seeds, 1801/1802, and sensor seeds 1901/1902.
  Each seed pair is tested with both controllers under nominal and combined
  faults: eight episodes total, with two independent grasp draws.
- Combined faults: 300 ms capture-to-delivery delay, fourfold noise standard
  deviation from 4–7 seconds, and camera dropout from 5–6.2 seconds.
- Shared success test: complete the scheduled task, traverse the passage,
  settle within 10 mm XY placement tolerance, and record no prohibited contact.
  Strict success additionally requires zero final optimizer rejections.
  Computation compliance is reported separately.
- Frozen settings/source, balanced method order, one math thread per worker,
  and two verified distinct physical cores. A complete retired-seed nominal
  admission task passed before fresh trials began.

## Results

Each row contains two trials. XY error and optimizer time are means of the two
per-episode measurements. The two sensing conditions reuse the same grasp draws.

| Sensing | Controller | Task successes | Strict successes | Collision trials | XY error (mm) | Mean optimizer time (ms) |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Nominal | Our directional MPC | 2/2 | 2/2 | 0/2 | 4.026 | 39.10 |
| Nominal | Published OF-SMPC adaptation | 2/2 | 2/2 | 0/2 | 4.096 | 1,079.81 |
| Combined faults | Our directional MPC | 2/2 | 2/2 | 0/2 | 3.715 | 36.78 |
| Combined faults | Published OF-SMPC adaptation | 2/2 | 2/2 | 0/2 | 3.784 | 1,084.68 |

Neither controller rejected a solve in these eight episodes. Both completed
nominal tasks in 14.0 simulated seconds and combined-fault tasks in 15.9 seconds.
Both used 19 observation-hold updates per combined-fault episode.

Across conditions, mean XY error was 3.871 mm for ours and 3.940 mm for the
reference. The roughly 0.070 mm difference is too small, on too few draws, to
support an accuracy advantage. There is no observed task-success or collision
advantage here. The slightly smaller combined-fault errors do not show that
faults improve accuracy: pausing changes the trajectory, and the sample is tiny.

Mean logged optimizer time across episodes was 37.94 ms versus 1,082.25 ms,
a ratio of 28.53. This average includes the shared deterministic continuation;
it excludes observation-hold records. The reference's 360 held-phase planning
calls averaged 1,661.91 ms. These numbers describe these implementations,
formulations and hardware, not a lower bound on the published method's runtime.

| Controller | Full controller updates over 100 ms | Episodes meeting computation budget on every update |
| --- | ---: | ---: |
| Our directional MPC | 0/598 | 4/4 |
| Published OF-SMPC adaptation | 360/598 | 0/4 |

Every reference held-phase update exceeded 100 ms. **Physics pauses during
solves**, so reference task success is an offline simulation result, not evidence
of a functioning 10 Hz physical controller. The reference's one-time backend
construction/compilation took 170.75 seconds, before trial timing; the compiled
functions were reused with fresh episode estimator/gain initialization.

![Matched Franka pilot](../results/franka_literature_v2/figures/comparison.png)

## What is and is not being compared

This is a published-planner transfer, not a reproduction of the authors' native
mobile-robot experiment or an established ranking against the best 2026 method.
The original native-task reproduction is retained separately in
`results/messerer_comparison_v1`.

Our directional controller freezes its empirical horizon covariance forecast
inside each solve and uses hard directional object margins. The reference
optimizes future feedback gains and covariance using the author's augmented
recursion, a Markov joint-process approximation, instantaneous future geometric
camera information and soft expected object-violation penalties. Both use our
current estimator, pause wrapper and post-release continuation. Their risk and
process models differ; this is not an isolated ablation of feedback optimization.

The reference uses a disclosed conservative numerical variant: penalty variance
is projected variance plus 1e-6. This differs from optimizing the author's
variance slacks without that restriction, and from version 1's pointwise
variance floor. Its camera forecast does not predict hidden future dropout or
in-flight delayed acquisitions. Combined faults therefore extend its original
instantaneous-sensing assumptions. See the complete
[protocol and adaptations](FRANKA_LITERATURE_SPEC.md).

Two independent grasp draws cannot establish statistical superiority. Synthetic
pose inputs, exact encoders, a welded position-only uncertain grasp and a
covariance model with known calibration limitations further restrict transfer
claims. No calibrated collision-probability or physical-robot safety guarantee
is established by this pilot.

## Verification and evidence

- All **117 tests passed**, including original-author recursion checks,
  derivatives, the full-task admission gate and unfinished-case accounting.
- All eight outcomes and aggregate reports were reconstructed from raw files.
- All 98 frozen source/configuration/vendor inputs matched their archived and
  current hashes at audit time. Paired hidden grasp resets and worker affinity
  were checked.
- All 360 reference planning records were replayed through the generic pinned
  author covariance recursion: 2,160 prediction steps, zero unreplayable records.
  Maximum state-covariance discrepancy was 1.36e-20; current world prior
  discrepancies were below 7.12e-20. Minimum augmented eigenvalue was about
  -1.19e-21, consistent with floating-point roundoff.
- All cases finished. No interrupted, unattempted or execution-error cases were
  counted as task failures or omitted from a planned denominator.

The [complete archive](../results/franka_literature_v2/README.md) includes raw
trajectories, optimizer/belief logs, effective settings, source snapshots,
per-update reference records, audit scripts, figures and validation output.
Numerical development on retired seeds is preserved separately in
`results/franka_reference_numerical_development_v2`.
The [interrupted version-1 diagnostic](FRANKA_LITERATURE_V1_DIAGNOSTIC.md) remains
excluded from these results; its data have not been overwritten.

## Reproduce

From the repository root, using the optional runtime in
`requirements-franka-benchmark.txt`, choose a fresh output directory:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.experiments.compare_franka_literature \
  --settings configs/franka_literature_v2_study_config.json \
  --output outputs/runs/franka_literature_v2_reproduction
```

The complete nominal admission check runs before fresh paired episodes. Existing
archives remain unchanged. A next substantive study should increase paired
sample size and add regimes where viewpoint-dependent information materially
changes the task, while retaining matched sensing and explicit runtime accounting.
