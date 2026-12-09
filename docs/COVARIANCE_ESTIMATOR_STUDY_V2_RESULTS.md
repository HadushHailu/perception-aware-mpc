# Frozen covariance-calibration study: results

The single estimator-only evaluation is complete: **300 fresh seed blocks,
900 shared observation streams, 3,600 filter evaluations and 432,000 posterior
updates**. All cases completed, with no parameter search, extra evaluation batch,
robot episode or MPC call. Twenty-two targeted checks passed before freezing;
an independent audit of all 300 saved raw blocks passes.

The main finding is that paired-camera adaptation substantially reduces
transient overconfidence and estimation error, but **does not attain nominal
95% joint coverage throughout the noisy outage window**. Its near-correct pooled
coverage conceals this shortfall. These conclusions concern the restricted
synthetic matched-model experiment, not manipulation or a universal estimator
ranking.

## Primary result

S2 increases camera noise standard deviation fourfold during [4,7) s and removes
both observations during [5,6.2) s. The primary window is [4,7) s. All methods
receive identical measurements and share the state prior and known process Q.

| Estimator | Observed 95% joint coverage, with paired-block 95% interval | Position RMSE | Mean NEES | Mean 95% ellipsoid volume |
| --- | --- | --- | --- | --- |
| F-N: nominal fixed | 27.31% [25.00, 29.69] | 4.279 mm | 20.643 | 90.03 mm³ |
| F-D: development-fitted fixed | 68.89% [65.98, 71.66] | 3.240 mm | 6.762 | 181.07 mm³ |
| A-P: paired-camera adaptation | **90.22% [88.03, 92.20]** | **2.579 mm** | 3.724 | 240.38 mm³ |
| A-VB: published VB-AKF configuration | 72.01% [68.80, 75.03] | 2.922 mm | 6.209 | 166.32 mm³ |

The predeclared primary endpoint is each seed's absolute 95% coverage error,
then its paired mean difference. It falls from 67.69 percentage points for F-N
to 10.84 points for A-P. The A-P minus F-N contrast is **-56.84 percentage
points**, with 95% interval **[-59.43, -54.24]**. This is distinct from taking the
absolute error of pooled coverage. All intervals resample whole seed blocks,
preserving correlated time samples, methods and conditions, using 10,000 draws.

Descriptive secondary contrasts in that same endpoint favor A-P over F-D by
15.87 points (interval [13.40,18.39]) and over A-VB by 14.04 points
([11.82,16.39]). These secondary intervals do not establish general algorithm
superiority. VB retains the paper's example parameters without tuning; its
forgetting rate and six-channel parameterization differ from A-P's scalar EWMA.
A comparison of optimally tuned algorithm families has not been performed.

Larger regions contribute to improved coverage, but the effect is not merely
covariance inflation: position error also decreases in this window. Even so,
A-P's upper coverage bound is below 95%. Learning a useful R scale has not
made its posterior P exactly calibrated through an abrupt transition.

![Noise, outage and recovery evolution](../results/covariance_estimator_study_v2/figures/S2_evolution.png)

## Why aggregate calibration is insufficient

A-P's S2 coverage over all scored times [1,12) s is **94.87%**, with interval
[94.17,95.52]. That aggregate includes nominal and recovery periods. The same
estimator reaches only 90.22% in the primary noisy window and 91.25% during the
outage itself. A pooled result alone would obscure the transient overconfidence.

The other joint coverage levels show the same shortfall in the noisy window:
A-P's 50/80/90/95/99% regions achieve 41.54/71.50/83.43/90.22/96.78% coverage.
Its normalized squared errors along the three fixed axes average approximately
1.28, 1.14 and 1.30, compared with the ideal value one. Directional and
multi-level checks therefore matter alongside the mean NEES and one coverage
percentage. No physical passage orientation or anisotropic fault family is
tested by these fixed-axis diagnostics.

The development-fitted fixed reference is conservative during nominal sensing:
S0 baseline coverage is 99.71%, with mean region volume 126.84 mm³. Nominal fixed
coverage is 95.51% with 45.66 mm³, and A-P is slightly conservative at 96.50%
with 50.87 mm³. An informed fixed compromise helps in the fault window but pays
for it in nominal sharpness. Its development fit was frozen at 3.2327 and was
not refitted to evaluation data.

The [uncertainty-bin reliability figure](../results/covariance_estimator_study_v2/figures/S2_reliability.png)
uses development-frozen edges. The machine-readable analysis includes all
180 condition/method/axis/bin cells, 126 nonempty cells and two sparse nonempty
cells. Sparse cells are flagged, not merged after observing outcomes. Pooled
bin agreement should also be interpreted alongside the phase-specific results.

## Outage propagation and recovery trade-offs

Every method propagates P with Q while no images arrive; the unobserved mean
stays unchanged. A-P's learned scale holds during the outage. VB forgets its
noise-prior sufficient statistics without a likelihood update. Its inverse
expected-precision ratio also holds during missing observations.

The median A-P scale reaches the predeclared response threshold 12.8 at 4.7 s,
0.7 s after noise onset, and returns below 1.5 at 8.4 s. The frozen VB
configuration does not reach 12.8 before the noisy window ends, nor return below
1.5 before the observation horizon ends. These are censored threshold outcomes,
not reasons to tune and rerun the study.

Recovery depends on the diagnostic. After reacquisition at 6.2 s, A-P first
enters the specified 92.5%-97.5% coverage band for five consecutive ticks at
6.8 s; VB does so at 7.7 s. After nominal noise resumes at 7 s, A-P's first
qualifying run begins at 9.7 s, while VB's begins at 7.7 s. A-P becomes temporarily
conservative as its noise estimate falls. The first sustained band entry is a
descriptive, non-monotonic recovery measure, not permanent conditional coverage.

Over [7,12) s, A-P's coverage is 96.68% and RMSE 1.637 mm; VB's are 96.55%
and 1.908 mm. No single method is declared best on every transient metric.
The full [analysis](../results/covariance_estimator_study_v2/analysis.json)
retains all conditions, windows, uncertainty sizes, whitened moments, likelihood,
innovation, runtime and recovery outcomes.

## Integrity and limits

The [independent audit](../results/covariance_estimator_study_v2/independent_audit.json)
confirms matched truth/noise draws, exact dropout masks, positive covariances,
correct outage Q propagation and the primary point estimate. Maximum matched
noise discrepancy is 1.74e-17 m; maximum outage covariance discrepancy is
2.55e-21. Frozen source/configuration hashes remain unchanged. No cases were
omitted or replaced. Fixed-R covariance/volume is deterministic given this
schedule, so its across-seed volume intervals are effectively zero-width;
that says nothing about physical certainty.

This evaluates synthetic 3D grasp-offset estimation with independent Gaussian
camera errors, a shared scalar variance shift, matched known Q and no delay.
It does not test camera images, shared bias, correlated errors, imperfect motion
models, moving Franka trajectories or physical collision risk. The earlier
stationary Franka replay is separate development evidence and was not pooled.
The paper's VB configuration was qualified, not exhaustively tuned, and this
experiment does not reproduce its original benchmark.

The supported conclusion is: **online noise adaptation can materially improve
position uncertainty during sensing faults, while aggregate calibration can
hide transient miscalibration. Adapting R does not guarantee calibrated P.**
Whether this improves manipulation remains unanswered. A downstream Franka
comparison still requires its separate finite controller/physics admission.

The [result directory](../results/covariance_estimator_study_v2/README.md)
contains frozen inputs, source snapshots, all raw posterior/measurement arrays,
case ledger, bootstrap summaries, scientific PNG/SVG figures and completion
receipts. The [protocol](COVARIANCE_ESTIMATOR_STUDY_V2.md) remains unchanged from
its pre-execution version.
