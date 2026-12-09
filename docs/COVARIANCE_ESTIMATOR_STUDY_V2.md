# Frozen estimator-only study, version 2

This amendment replaces only the provisional two-filter diagnostic in the
[study plan](COVARIANCE_CALIBRATION_STUDY_PLAN.md). Four qualified estimators run
on 300 independent seed blocks, three conditions each: 900 streams and 3,600
filter evaluations. It runs before robot admission because it has no physical
trajectory, controller or manipulation dependency. The separate 240-episode
manipulation proposal remains locked and is not launched by this protocol.

The [configuration](../configs/covariance_estimator_study_v2.json) fixes seed
selection, metrics, windows, estimator parameters, development references and
stop rules before evaluation. Preparation audits seed history, replays existing
development streams only to set variance-bin edges, and writes source/config/
development hashes, source snapshots and the complete unattempted case ledger.
Execution verifies that frozen receipt and refuses existing run results or
changed inputs. Preparation is not evaluation.

## Inputs and methods

Use twelve-second, 100 ms grasp-frame random walks, with the declared Gaussian
state prior, known matched Q and two independent camera errors. The nominal
measurement covariance is fixed at (3 mm)^2 I before each capture. S0 is nominal;
S1 increases standard deviation fourfold during [4,7) s; S2 adds a simultaneous
camera outage during [5,6.2) s. Delay and external forces are zero. Random draws
are consumed during outages and reused across conditions and methods. Truth and
fault schedules are evaluator-only. These are synthetic offset trajectories,
not Franka joint motion or RGB-D image estimates.

F-N, F-D and A-P retain their qualified Kalman predictors. F-D reuses the existing
development fit, 3.232731461358079, without refitting. A-P uses rate 0.2 and bounds
[1,100]. A-VB retains the independently implemented 2009 algorithm, six whitened
noise channels, rho=1-exp(-4) per 100 ms, two iterations and alpha0=beta0=1.
Parameters and the four original development seed blocks are read from hashed
qualification receipts. There is no parameter search.

The fixed nominal R makes the noise specification independent of the scored
measurement. Innovation scores use the pre-adaptation state/noise parameters.
The adaptive methods still need not have exact chi-square predictive laws.
The earlier stationary Franka adapter's measured-position plug-in R is outside
this frozen evaluation; its scores must not be pooled with these results.

## Endpoints and interpretation

The primary contrast is unchanged: A-P minus F-N mean **per-seed absolute 95%
coverage error** in S2 during [4,7) s. Calculate each seed's coverage over that
window, subtract 0.95, take its absolute value, then average paired differences.
This finite-window measure is affected by temporal dependence and sampling
variation; it is not a proof of conditional calibration. Also report marginal
coverage and its absolute error, keeping those aggregations distinct.

Secondary paired contrasts are A-P minus F-D, A-VB minus F-N and A-P minus A-VB.
Their confidence intervals are descriptive; there is one primary contrast and
no collection of unadjusted superiority tests. Report negative outcomes.

Exclude [0,1) s initialization. Summarize baseline [1,4), noise [4,7), outage
[5,6.2), recovery [7,12), and all-scored [1,12) s. Report 50/80/90/95/99% joint
ellipsoid coverage; position RMSE; NEES distributions; Gaussian NLL; logdet P;
95% ellipsoid volume; whitened bias/second moments; normalized errors along
three fixed grasp axes; observation age; pre-adaptation NIS; noise response;
and per-update wall time. Axes are proxies only: no physical passage normal or
anisotropic error family is tested here. Lower NEES is not automatically better.

Five uncertainty bins per axis use posterior-variance quintiles pooled across
all methods/conditions on the original development streams after initialization.
Freeze those edges during preparation, with unbounded outer bins. Do not merge
or reselect bins using evaluation outcomes. Report bin counts and distinct seeds;
bins with fewer than 30 represented seeds are flagged for limited interpretation.
Compare binned RMSE with root mean predicted variance.

Resample whole paired seed blocks, retaining every method, condition and time.
Use 10,000 fixed-seed bootstrap draws and percentile 95% intervals. Nonlinear
summaries, including RMSE and binned reliability, are recomputed within draws.
Time samples are not independent trials. For plots, coverage across seeds at each
timestamp is shown separately from within-seed window coverage.

Report the first five consecutive ticks whose marginal 95% coverage is between
92.5% and 97.5%, after reacquisition at 6.2 s and noise return at 7 s. A response
may be censored at 12 s. This descriptive return-to-band criterion is not a
calibration guarantee. Noise-scale response reaches median 12.8 during [4,7);
return reaches median <=1.5 during [7,12). VB's curve is the mean of six inverse-
precision channels, not a learned common scalar. Missing thresholds are censored.

## Integrity and stopping

Seed blocks 760000000 through 760000299 are fixed before outcomes and audited
against seed-bearing JSON in configs/results/outputs. The audit cannot establish
freshness against unrecorded runs, implicit ranges or non-JSON records. Retire
all development and qualification seeds; none is pooled with evaluation.

Save public measurements, availability, simulator truth, full posterior means/P,
noise parameters, NIS and runtime in per-seed compressed arrays. Hash each file.
Record every case as unattempted, completed or failed. Nonfinite state/covariance,
source changes or infrastructure errors stop execution and preserve partial data.
Scientific underperformance never triggers replacement, extra seeds or tuning.
No automatic resume or second evaluation batch is supported in this version.

The four-estimator amendment and estimator-first ordering do not relax robot
admission, rare-collision claims or the original manipulation stop rules.
