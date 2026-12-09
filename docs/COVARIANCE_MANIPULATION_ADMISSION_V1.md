# Covariance study: finite manipulation admission

This is the downstream engineering gate for the completed estimator study.
Its purpose is to establish that the existing fixed-base Franka experiment can
support the planned manipulation comparison. It is not a new statistical
evaluation, an estimator tuning opportunity, or evidence of collision-risk
calibration. The 300-seed estimator results remain frozen.

The companion admission configuration fixes twelve possible full tasks, using
retired grasp/sensor seeds 901/1001. Run all four nominal cases first, then S1,
then S2, in D-F, D-A, G-F, G-A order. Stop immediately on a nominal admission
failure or an infrastructure/data-integrity failure. Retain scientific fault
failures as outcomes; do not retry or replace them. There are no additional
short robot gates. Instantiation and identical-observation checks advance no
physics and consume no task episodes.

Reuse the prepared 180 mm passage, ideal initial grasp, 100 ms control period,
three-step horizon, 18 s timeout, 10 mm XY placement tolerance, three-frame
reacquisition rule, and frozen motion model. Keep the existing exact-Hessian
optimizer, 400 iterations and five CPU seconds per solve. Geometry, release
rules, estimator parameters and objective weights are unchanged. Optimization
runs with physics paused; timing is descriptive offline compute cost.

D-F/D-A use deterministic planning with nominal/adaptive measurement noise.
G-F/G-A use the existing frozen Gaussian prediction with nominal/adaptive
measurement noise. Adaptive settings remain rate 0.2 and scale bounds [1,100].
The two adaptive controllers use the same qualified paired-camera estimator as
the estimator experiment. The development-fitted and VB filters remain in the
estimator-only study, as preplanned. No future gains or beliefs are optimized.

S0 has nominal sensing. S1 increases noise standard deviation fourfold on
[4,7) s. S2 adds a both-camera outage on [5,6.2) s. All conditions have zero
delay and external force. Natural geometric field-of-view misses are counted
separately from scheduled missing observations. Noise draws are indexed by
capture tick and camera and consumed during misses. Different robot paths
produce different observations despite paired seeds.

The legacy camera covariance uses geometric quality at the noisy measured
position. It is a plug-in covariance. Do not interpret a robot innovation score
as a strict pre-measurement chi-square test. Saved world-position P includes
the declared encoder floor while held; it is distinct from local grasp P and
from the controller's future motion covariance. All raw P and mean estimates
are saved at command updates, including holds. Truth is reconstructed solely
for evaluation from recorded MuJoCo states, never supplied to a controller.

Before admission, verify the four instantiated mappings, identical observation
filter parity against the qualified estimator, zero delay, public/hidden input
separation, effective configuration/source hashes, and required legacy log
fields. Save source/config snapshots and a one-shot run marker. A second run
against the same frozen directory is refused.

Nominal admission requires completion, placement, valid passage, no legacy
forbidden contact, zero optimizer rejections, and at least 1 mm minimum signed
forbidden clearance at the initial and every recorded physics state. Strict
physical success also requires no negative sampled forbidden distance. Report
the legacy 0.5 mm contact-tolerance result separately. Clearance covers robot-
obstacle, distal robot-table and object-obstacle collision geometry, with the
existing exclusions: base/table mount, object/table support, robot/object grasp,
self-collision, floor and table legs. This is a sampled geometric check.

Fault cases need valid execution, termination, truth separation and complete
logging. Failure before a fault window ends is an incomplete exposure and is
not ranked as superior. Structural errors stop the gate. Scientific failures
with valid logs do not automatically invalidate the harness.

For each case retain full physics/observation recordings, P/error/coverage,
noise scales, prediction covariances, Gaussian margins, constraint slacks and
1 mm activity, holds, reacquisition, solver acceptance, placement, clearance,
and fault exposure. Report calibration separately for held-object baseline,
noise, outage and recovery windows; show denominators. One retired seed gives
descriptive engineering results, with no inferential intervals or rankings.

If this gate needs new optimizer development or substantial scene repair,
stop the manipulation extension. Do not launch the later 240-episode study.
Only a successful gate permits preparing its separate fresh-seed freeze.
