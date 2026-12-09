# Covariance study: manipulation admission results

The frozen engineering gate passes **all twelve prelisted tasks**, with
**1,680 optimizer calls, zero rejections, and twelve strict physical successes**.
The existing fixed-base Franka controller and fixture need no optimizer,
geometry, objective or estimator-parameter changes. The earlier 300-seed
estimator evaluation remains unchanged.

This is one retired grasp/sensor seed pair, 901/1001, reused across four
pipelines and three conditions. It is an engineering admission, not twelve
independent trials or a fresh comparative evaluation. The later 240-episode
study was not started. See the [pre-execution protocol](COVARIANCE_MANIPULATION_ADMISSION_V1.md)
and [archived receipts and logs](../results/covariance_manipulation_admission_v1/README.md).

## Task outcomes

Every case completes placement within the 10 mm XY tolerance, crosses the
passage correctly, and has no sampled forbidden penetration or legacy forbidden
contact. Minimum forbidden clearance ranges from **11.752 to 11.792 mm**, above
the 1 mm nominal admission gate. This global minimum is a finger/table distance;
it is not a measure of object/passage clearance alone.

| Condition | D-F placement error | D-A | G-F | G-A | Duration, all methods |
| --- | --- | --- | --- | --- | --- |
| S0: nominal | 3.775 mm | 3.754 mm | 4.842 mm | 4.834 mm | 14.0 s |
| S1: increased noise | 4.004 mm | 4.083 mm | 5.043 mm | 5.232 mm | 14.0 s |
| S2: noise and outage | 5.203 mm | 5.322 mm | 6.247 mm | 6.382 mm | 15.4 s |

D/G select deterministic/frozen Gaussian planning; F/A select nominal fixed/
paired adaptive measurement noise. All twelve cases retain the same motion
covariance model. Neither future feedback gains nor belief trajectories are
optimized. The Gaussian covariance forecast is updated between solves and
held fixed during each motion solve.

S1 delivers all 60 camera observations in the noisy window. S2 delivers 36
noisy-window observations and omits exactly 24 scheduled observations across
twelve ticks. There are no natural FoV misses or delayed deliveries. All fault
windows finish before termination. In every S2 case, the controller holds for
fourteen updates: twelve missing captures plus two reacquisition updates, and
resumes at 6.4 s. The resulting task extension is 1.4 s.

## Estimation changes without a task-performance gain

For held-object updates during [4,7) s, the two planning modes have nearly
identical estimation errors within each noise-estimation setting:

| Condition | Fixed position RMSE | Adaptive position RMSE |
| --- | --- | --- |
| S1 | 6.623 mm | 1.738 mm |
| S2 | 4.723 mm | 1.189 mm |

The S2 95% ellipsoid contains the truth at 15/30 fixed and 30/30 adaptive
updates. Mean region volume rises from 218.4 to 411.0 mm³. These are thirty
correlated samples from one retired seed, with a held-world covariance that
includes an encoder floor. They do not establish calibrated 95% coverage and
are not pooled with the independent synthetic estimator experiment. Its
[300-seed result](COVARIANCE_ESTIMATOR_STUDY_V2_RESULTS.md), including adaptive
transient undercoverage, remains the basis for statistical calibration claims.

The changed uncertainty reaches the Gaussian planner: during S2 [4,7), the
mean maximum recorded margin across planning updates is 6.103 mm for G-F and
6.596 mm for G-A. Holds have no new optimizer/constraint record. In the outage,
local posterior P increases by the declared Q at every tick while the local
mean remains unchanged. Thus covariance propagation and uncertainty-dependent
backoffs are operational.

Improved estimation does **not** improve completion, hold duration or placement
in this admission block. Adaptive placement errors are slightly larger in the
fault cases. No general ranking follows from this single reused seed.

Two observations limit the task's sensitivity. No object/obstacle constraint
is active at the declared 1 mm slack threshold; the smallest Gaussian
object/obstacle slack is about 16.5 mm. Table constraints do become active
during Gaussian lowering. Passage exit occurs at approximately 4.834–4.838 s,
before the outage starts at 5 s. The noisy window overlaps traversal, but the
outage does not challenge passage crossing. These facts explain why successful
execution alone supplies little evidence of an adaptation benefit.

![Retired-seed sensing-fault evolution](../results/covariance_manipulation_admission_v1/figures/S2_evolution.png)

## Verification, runtime and artifacts

Fifteen targeted tests passed before execution. The four instantiated filters
exactly match the qualified F-N/A-P estimators on all three existing stationary
streams; no optimizer or physics task is run during that check. A temporary
plumbing audit also replayed an old fixed-noise task; its historical missing
R-scale field was supplied as one in the temporary copy only. No archived
recording was modified.

Independent replay checks cover all **86,800 physics transitions**, and signed
clearance queries cover **86,812 initial/physics states**. A separate audit
checks all 1,736 saved posterior updates, case accounting, source integrity,
controller configurations and outage Q propagation. Maximum independently
recomputed NEES difference is 1.42e-14; maximum local outage covariance
discrepancy is 1.06e-20 m² and local mean change is 1.77e-16 m.

Per-case optimizer p95 ranges from 20.91–21.98 ms for deterministic planning
and 30.38–32.78 ms for Gaussian planning. All measured command updates fit
100 ms in this offline run. Backend compilation is separate, physics pauses
during solves, and this is not a real-time scheduling validation.

The result archive contains all case summaries, raw posterior/error updates,
controller/observation logs, source/config snapshots, figures and a three-view
S2 G-A replay with pre-noise, outage, reacquisition and final-placement stills.
The complete MJB/physics-state recordings remain in the corresponding ignored
local output directory and are referenced by checksums. No new evaluation
seeds, replacement runs, parameter searches or solver development were used.

The admitted setup is ready for a separately frozen fresh-seed evaluation.
The supported result here is narrower: **adaptation improves estimation in this
admission case and changes planning margins, while the manipulation outcomes
show no benefit.**
