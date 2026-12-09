# Fresh-seed covariance manipulation evaluation

**Completed 9 December 2026 UTC:** all 240 prelisted MuJoCo episodes, comprising
twenty independent paired seed blocks, four pipelines and three conditions.
No scientific failure was replaced, seed appended, or frozen controller,
estimator, scene or fault setting changed. The independent audit passes.

Online paired-camera noise adaptation substantially reduces fault-window
position error and fixed-filter overconfidence. Its reported robot position
covariances are conservative, rather than nominally calibrated across confidence
levels. The experiment establishes no strict-task success improvement: every
pipeline obtains 18/20 strict successes in every condition. All physical failures
begin before the noise change, and every outage begins after passage exit.

The [completed estimator study](COVARIANCE_ESTIMATOR_STUDY_V2_RESULTS.md) remains
the paper's primary calibration evidence. These robot results are a separate
application evaluation; the two datasets are not pooled. The paper does not
claim a new estimator, a new controller, published-controller superiority or
calibrated episode collision risk.

## Design and provenance

The [immutable protocol](COVARIANCE_MANIPULATION_STUDY_V1.md),
[preparation receipt](COVARIANCE_MANIPULATION_STUDY_V1_PREPARATION.md) and
[original preparation archive](../results/covariance_manipulation_study_v1/README.md)
predate collection. The separate
[completed evaluation archive](../results/covariance_manipulation_evaluation_v1/README.md)
contains outcomes, inference, audit receipts, figures, media and postprocessing.

| Item | Executed value |
| --- | --- |
| Independent units | Twenty paired grasp/sensor seed blocks |
| Grasp seeds | 770000000–770000019 |
| Sensor seeds | 770000100–770000119 |
| Matrix | 20 blocks × 4 pipelines × 3 conditions = 240 episodes |
| Order | Condition, pair, then balanced rotating pipeline order |
| Bootstrap | 10,000 whole paired-block draws; seed 880000101 |
| S0 | Nominal sensing |
| S1 | Camera noise standard deviation ×4 during [4, 7) s |
| S2 | Same noise change, plus both cameras absent during [5, 6.2) s |
| Camera delay | Zero |
| Collection | Offline closed loop, physics paused during solves; no rendering |
| Frozen receipt SHA-256 | `66797a411830cb2c0732bef63fcb95c3e96bc85fc1af47c496f662206b5909ed` |

D-F and D-A use deterministic MPC with nominal fixed R and paired adaptive R,
respectively; G-F and G-A use the corresponding estimators with Gaussian
chance-constrained MPC. All four use the same fixed-base Franka, table, initially
grasped object, static passage, target and observation-loss/reacquisition policy.
Both camera measurements are synthetic poses, with independent Gaussian errors
and a shared hidden noise scale. Rendered images do not drive the estimator.

The Gaussian controller forecasts covariance along the horizon at each
control update and freezes that forecast within each motion solve. It does
not jointly optimize future beliefs or feedback gains. The deterministic and
Gaussian formulations also differ in uncertainty costs, so their difference
is not a pure safety-margin ablation. Development-fitted fixed R and published
VB-AKF remain comparators in the separate estimator study, not these robot runs.

## Physical outcomes and application-primary contrast

Strict success requires completion, placement, valid passage, no legacy
forbidden contact and no negative sampled forbidden-geometry clearance.
The legacy contact rule tolerates penetration up to 0.5 mm; it is reported
separately. Object/table support, robot/object grasp, base/table mounting,
self-collision, floor and table legs are excluded by the frozen evaluator.

All 240 tasks complete and place the object within the 10 mm XY tolerance.
There are **216 strict successes**, **228 legacy physical successes** and
**zero optimizer rejections across 33,600 calls**. These are descriptive totals;
the 240 episodes are not 240 independent trials.

| Condition | Pipeline | Strict success | Legacy success | Mean final XY error (mm) | Duration (s) | Worst forbidden clearance (mm) |
| --- | --- | --- | --- | --- | --- | --- |
| S0 | D-F | 18/20 | 19/20 | 2.989 | 14.0 | −0.649 |
| S0 | D-A | 18/20 | 19/20 | 2.978 | 14.0 | −0.718 |
| S0 | G-F | 18/20 | 19/20 | 3.970 | 14.0 | −0.652 |
| S0 | G-A | 18/20 | 19/20 | 3.976 | 14.0 | −0.722 |
| S1 | D-F | 18/20 | 19/20 | 3.340 | 14.0 | −0.649 |
| S1 | D-A | 18/20 | 19/20 | 3.134 | 14.0 | −0.718 |
| S1 | G-F | 18/20 | 19/20 | 4.334 | 14.0 | −0.652 |
| S1 | G-A | 18/20 | 19/20 | 4.238 | 14.0 | −0.722 |
| S2 | D-F | 18/20 | 19/20 | 3.061 | 15.4 | −0.649 |
| S2 | D-A | 18/20 | 19/20 | 2.996 | 15.4 | −0.718 |
| S2 | G-F | 18/20 | 19/20 | 4.005 | 15.4 | −0.652 |
| S2 | G-A | 18/20 | 19/20 | 3.979 | 15.4 | −0.722 |

The frozen application-primary contrast is **S2 G-A minus G-F strict success
probability: 0.0 percentage points, conservative 95% CI [−19.68, +19.68]**.
Matched counts are eighteen both-success pairs, two both-failure pairs and
zero discordant pairs. The interval uses simultaneous Clopper–Pearson bounds
on the two discordance probabilities. Each individual 18/20 proportion has
an exact marginal 95% CI of [68.30%, 98.77%]. Observed equality establishes
neither equivalence nor a small collision probability.

The S2 paired mean placement-error change is −0.026 mm, descriptive 95%
whole-block bootstrap CI [−0.104, +0.056] mm. Minimum-clearance change is
−0.012 mm [−0.032, +0.004] mm. Both use all twenty paired completed tasks,
including tasks that fail the physical criterion. Duration and hold counts
are identical within each pair. Secondary intervals are descriptive, with
no multiplicity-adjusted superiority claim.

![Physical outcomes](../results/covariance_manipulation_evaluation_v1/figures/application_outcomes.png)

## Position uncertainty, accuracy and sharpness

The evaluated P is held-object world-position covariance, including the encoder
floor. It is distinct from local grasp-offset P and the future motion forecast.
Scoring stops at physical release. Every reported window has all twenty
complete seed blocks per pipeline: baseline [1, 4), noise [4, 7), outage
[5, 6.2) and recovery [7, 8.5) s. Correlated time samples are never substituted
for independent seed blocks.

The true held grasp offset is constant under the weld, while filtering retains
a fixed nonzero diffusion Q. This application is not the matched random-walk
process model of the estimator-only experiment. Nominal geometric R is also a
plug-in evaluated at the noisy measured position. Ordinary innovation
chi-square calibration is not asserted for this robot implementation.

The table shows Gaussian-controller results. Deterministic-controller estimates
agree to the displayed precision in almost all cells; all four pipelines and
their full diagnostics remain in `analysis.json`.

| S2 window | Pipeline | Position RMSE (mm) | 95% coverage | Mean NEES | Mean 95% volume (mm³) |
| --- | --- | --- | --- | --- | --- |
| Baseline | G-F | 1.451 | 99.83% | 1.544 | 144.9 |
| Baseline | G-A | 1.423 | 100.00% | 1.380 | 162.3 |
| Noise | G-F | 5.165 | 40.33% | 15.953 | 207.0 |
| Noise | G-A | 1.764 | 100.00% | 1.258 | 409.5 |
| Outage | G-F | 5.248 | 45.00% | 14.482 | 255.5 |
| Outage | G-A | 1.752 | 100.00% | 1.116 | 432.9 |
| Recovery | G-F | 3.260 | 65.00% | 7.663 | 148.0 |
| Recovery | G-A | 1.660 | 100.00% | 0.924 | 504.0 |

For S2's noise window, G-A minus G-F RMSE is **−3.401 mm**, descriptive 95% CI
**[−3.984, −2.829] mm**. The coverage change is +59.67 percentage points
[+48.17, +71.67]. The mean per-seed absolute 95%-coverage error falls from
54.67 to 5.00 percentage points: difference −49.67 points
[−61.67, −38.17]. RMSE is recomputed inside each whole-block resample.

The S1 noise-only window gives a consistent accuracy result: G-F RMSE is
4.916 mm [4.438, 5.428], versus G-A 1.792 mm [1.522, 2.043]. Coverage changes
from 29.50% [21.50%, 37.83%] to an observed 100%.

Higher coverage here does not mean exact calibration. G-A's uncertainty volume
is larger, its mean NEES is below the three-dimensional reference value of 3,
and its coverage curve lies above the nominal diagonal at lower confidence
levels too. Recovery retains particularly large covariance. Even nominal
fixed-filter uncertainty is conservative before the fault. Thus adaptation
corrects much of the fault-induced overconfidence while leaving substantial
overdispersion. Bias, directional errors and covariance shape must be read
alongside coverage; those diagnostics are retained in the archive.

In the S2 noise window, world x/y/z normalized squared errors are
[5.192, 4.578, 6.183] for G-F versus [0.385, 0.381, 0.492] for G-A; the
per-axis reference is 1. Marginal 95% coverages are [67.00%, 66.83%, 62.83%]
versus [99.50%, 100.00%, 99.83%]. Thus the scalar NEES result is supported
by all three axes. Whitened mean errors and off-diagonal second moments
remain nonzero in the finite sample; adaptation does not produce an empirical
identity second-moment matrix. These are descriptive diagnostics, not additional
independent hypothesis tests.

Bootstrap intervals at observed 100% coverage can be [100%, 100%] because every
resampled seed has the same observed coverage. These intervals do not certify
population coverage or eliminate unobserved failures. Variance reliability uses
admission-frozen bins without merging; fourteen of the 180 condition/method/
axis/bin cells have fewer than ten represented seed blocks and are flagged.

![Multilevel calibration](../results/covariance_manipulation_evaluation_v1/figures/S2_multilevel_coverage.png)

## Covariance evolution, holds and constraint activity

During camera absence, the local grasp mean stays constant and local covariance
grows by the fixed Q increment. Independent checks of 960 outage transitions
give a maximum covariance discrepancy of 1.885 × 10⁻²⁰ m² and local mean change
of 2.11 × 10⁻¹⁶ m. This verifies the implemented propagation, not calibration
of its process model. R adaptation receives no paired measurements during the
outage; the larger covariance inherited from the noisy observations persists.

All eighty S2 cases encounter twelve missing-observation ticks and two additional
reacquisition holds: fourteen holds in total. The shared policy resumes task
motion after three valid observation frames. S2 duration is 15.4 s versus 14.0 s
in S0/S1. This is a shared observation-availability policy, not evidence that
adaptive uncertainty alone caused safer stopping.

The object/obstacle and hand/obstacle planned constraints are inactive in all
240 cases under the frozen 1 mm activity threshold. Their minimum planned
slacks are 14.253 mm and 3.426 mm, respectively. Table constraints are active
during lowering. Gaussian margins change with P, but changed margins do not
establish a realized safety improvement. No motion solves occur during the
observation holds; the margin plot leaves those times unfilled.

The mean maximum accepted planning margin across seed blocks increases from
6.081 mm (G-F) to 6.634 mm (G-A) in the noise window, and from 6.518 to
7.290 mm in recovery. These are descriptive margin responses in a task with
inactive obstacle constraints, rather than evidence of reduced collision risk.

![Uncertainty evolution](../results/covariance_manipulation_evaluation_v1/figures/S2_evolution.png)

## Failure timing and study sensitivity

The same two seed blocks, 3 and 18, fail strict physical criteria across all
twelve method/condition combinations. All 24 minimum-clearance failures are
**gripper-hand/obstacle interactions during transfer**, with first negative
sampled clearances between 2.758 and 3.008 s, before the noise increase at 4 s.
Worst clearances range from −0.722 to −0.112 mm. Twelve cases also exceed the
legacy contact tolerance; twelve have negative geometry within that tolerance.
Calling all placements successful would conceal these physical failures.

The first failed case in frozen order is `S0_p03_G-F`: the hand contacts the
left wall, with minimum signed clearance −0.652 mm at 2.770 s, despite eventual
placement. Its planned hand constraint retains positive slack. This documents
a discrepancy between accepted planning constraints and realized collision
geometry; the experiment does not isolate its cause. It cannot be attributed
to the later camera-noise change, nor resolved by claiming object-position
coverage alone guarantees whole-robot clearance.

Every S2 passage exit occurs between 4.816 and 4.850 s, before the outage
begins at 5 s. These were declared sensitivity limits in the pre-execution
protocol and were retained. The experiment therefore tests outage estimation,
holds and later placement after passage, not uncertainty-driven navigation
through the passage while blind. No causal decomposition of calibration,
shared holds and geometry is identified by this design.

![First failure block](../results/covariance_manipulation_evaluation_v1/figures/first_failure_clearance.png)

## Numerical reliability and independent verification

All cases and their original endpoint/posterior hashes match the frozen ledger.
The audit links per-case physics replay receipts covering **1,736,000 physics
transitions** and **1,736,240 signed-clearance state samples** to the saved
recordings, independently recomputes physical success and all posterior NEES
values, and verifies source/configuration identity. Maximum independent NEES
discrepancy is 2.84 × 10⁻¹⁴; all position covariances are positive definite.
The earlier estimator and admission archives remain unchanged.

Per-episode optimizer p95 times range from 19.78 to 37.16 ms. The largest
optimizer call is 63.38 ms and largest recorded command update is 63.90 ms.
Backend construction reaches 9.62 s. These are descriptive measurements from
offline collection with physics paused, not a wall-paced or hard-real-time
evaluation. Rendering and postprocessing occur only after collection.

The earlier 21 targeted preparation tests remain the test evidence for the
unchanged frozen production sources. Postprocessing is checked by execution,
independent numerical/endpoint audits, visual inspection and archive integrity
verification; it starts no additional controller or plant episode.

## Media, reproducibility and supported conclusion

The [four-panel S2 replay](../results/covariance_manipulation_evaluation_v1/media/S2_first_pair_comparison/comparison.mp4)
uses the first prelisted seed pair for all four pipelines, as fixed before
collection. Its labels show simulated time, hidden evaluator fault state,
controller holds, last-tick error, sqrt(trace P) and held-estimator R scale.
The scalar uncertainty label is not a 95% bound. Early endings would retain
and label the final state; none of these episodes ends early.

The [first failure replay](../results/covariance_manipulation_evaluation_v1/media/first_failure/replay.mp4)
shows overview, top and wrist views of `S0_p03_G-F`. **It is a failed physical
task with eventual placement**, not a success demonstration. Fixed snapshots
cover pre-noise, outage, reacquisition and final states in the comparison;
the failure clip includes snapshots around its minimum clearance. These are
recorded-state simulation replays, not rendered-image perception tests.

The compact archive preserves original case summaries and posterior updates
for statistical reanalysis, effective input snapshots, audit receipts, supporting
compressed logs and raw-data hashes. Large model binaries, full physics arrays
and dense clearance traces remain in the ignored local `outputs/` directory;
full physics replay and rerendering require those raw files. The archive README
gives the exact reanalysis command and distinguishes collection `STATUS.json`
from final `COMPLETION.json`.

**Supported paper conclusion:** paired-camera measurement-noise adaptation
substantially improves estimation accuracy and reduces overconfidence under the
evaluated noise changes and outages, but it does not make robot covariance
nominally calibrated across confidence levels. In this fixed-base application,
it produces no demonstrated strict-task benefit. Pre-fault hand contacts,
inactive passage constraints, post-passage outages, synthetic sensing, shared
holds and twenty independent seed blocks limit broader control and safety
claims. The completed 300-seed estimator study and this finite robot evaluation
are ready for paper synthesis; no additional experiments or solver development
are implied by these results.
