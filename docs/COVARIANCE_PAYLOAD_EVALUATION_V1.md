# Fresh paired evaluation of covariance calibration during passage transport

This protocol freezes a downstream evaluation on the admitted wider-passage
fixture. The primary question remains whether adapting camera measurement noise
improves the agreement between reported position covariance and actual error.
The secondary question is whether that change improves manipulation outcomes.
The completed estimator study and earlier 240-case robot study remain separate.
This preparation starts zero robot episodes or optimizer calls.

## Design and fixed budget

Use 30 new independent seed pairs, each in four cases: G-F and G-A under S0
nominal sensing and S2 combined noise/outage. The total is exactly 120 episodes.
G-F uses nominal fixed measurement covariance; G-A uses the existing paired-
camera adaptation. Both use the same frozen-Gaussian MPC and consistent gripper
support-plane acceptance adapter. Covariance is forecast along the horizon and
held fixed within each solve; future belief is not jointly optimized.

Copy the effective configuration and motion model from the completed payload
setup v3. Retain the 220 mm passage, 140 x 50 x 60 mm, 0.15 kg ideal-weld payload,
reference trajectory, heights, 3-step horizon, costs, risk parameters, solver,
physics, synthetic wrist/overview pose sensors and loss/reacquisition guard.
There is no physical pickup, camera-image pose estimation, imposed delay,
external force or mobile base in this evaluation.

S2 camera noise standard deviation is multiplied by four during [1.5,7) s;
both cameras are absent during [4.4,5.2) s. S0 has neither scheduled fault.
Use the same grasp and sensor seeds across all four cases in each block;
sensor draws are consumed through missing frames. The world observations can
differ because the two controllers follow different trajectories.

The explicit seed list uses grasp seeds 780000000–780000029 and sensor seeds
780000100–780000129. Check existing recorded JSON/JSON.gz seed-bearing fields
before freezing; document the scope and limitations of this history audit.
Run pairs in increasing index, S0 then S2, with method order alternating by
(pair index + condition index) parity. Each method runs first 15 times per
condition. Never replace seeds, retry scientific failures, add samples or tune
settings after viewing outcomes.

Thirty pairs are a fixed resource-limited estimation study, not a powered
rare-collision or equivalence trial. Report the precision limit before collection:
with zero discordant success outcomes, the chosen conservative paired interval
still includes meaningful positive and negative differences. No power claim is
inferred from the successful reused engineering pair.

## Primary calibration endpoint

For each S2 case, during the noise window [1.5,7), compute the fraction of the
55 scheduled held-object posterior updates whose 3-D position NEES is at most
the chi-square 3-degree-of-freedom 95% threshold. Use recorded world-position P,
including the encoder floor, and evaluator-only object truth. The per-seed
endpoint is the absolute difference between this coverage and 0.95. The primary
contrast is the mean G-A minus G-F per-seed absolute error; a negative value
favours adaptation on this endpoint.

A primary pair is complete only if both cases contain all expected updates and
the object is held throughout the window. Do not pool independent time ticks or
silently shorten the window. Report the conditional complete-pair estimate,
complete/partial counts, early termination and reasons. Require at least 24
complete pairs for a prespecified primary interpretation; otherwise label that
endpoint inconclusive. Also report worst-case full-30-pair effect bounds,
allowing each missing coverage-error value to range from 0 to 0.95 while retaining
known values. These identification bounds address missing outcomes; they are
not sampling confidence intervals. Do not assert an all-pair improvement if
missing-outcome bounds admit the opposite sign.

Bootstrap 10,000 whole seed blocks with seed 880000201, preserving method,
condition and time-series pairing. Use percentile 95% intervals; reweight complete
pairs inside each resample and report usable draws. Mean per-seed absolute error
is the declared endpoint; absolute error of pooled coverage is a separate
summary. Small coverage error alone does not establish useful calibration.
Report multilevel 50/80/90/95/99% coverage, NEES, covariance volume, log determinant,
Gaussian NLL, directional normalized error and uncertainty sharpness alongside it.

Secondary windows are baseline [1,1.5), outage [4.4,5.2), and recovery [7,8.5),
with 5, 8 and 15 expected updates. These are short descriptive windows. Report
all nominal-condition calibration for the same periods. Calculate aggregate
RMSE as the square root of the equal-seed mean squared error and recompute it
inside each bootstrap replicate. Do not claim ordinary robot NIS chi-square
calibration under the plug-in measurement geometry model.

## Manipulation and exposure outcomes

The application contrast is the all-30-pair S2 difference in strict physical
success, G-A minus G-F. Success requires the existing completed/settled placement,
valid passage and contact criteria plus nonnegative minimum forbidden native
mesh clearance. Retain every scientific failure, including failure before the
fault and failed optimization. Use conservative paired discordance intervals
(Bonferroni simultaneous Clopper–Pearson bounds), and marginal exact binomial
intervals. Do not interpret zero observed difference as equivalence.

Secondary outcomes are final XY error, duration, minimum clearance, per-group
arm/gripper/payload clearance, rejection count, controller holds/reacquisition,
solver runtime, covariance margins, and active obstacle-constraint updates.
Continuous placement/duration/clearance contrasts use jointly completed pairs
with their denominators shown; also show every case's final state and minimum
clearance so incomplete runs cannot appear safer by stopping early. Break out
pre-fault and post-fault failures. Intervals on secondary endpoints are
exploratory/descriptive, without multiple-comparison superiority claims.

Independently verify noisy observations before entry and during footprint
occupancy, and occupancy at actual outage onset before exit below the wall top.
An episode ending before 4.4 s cannot pass outage exposure. All cases remain in
the primary success analysis even if exposure misses the passage. Report a
separate sensitivity analysis on pairs where both methods meet exposure criteria;
this subset may be selected by controller behaviour and is not a randomized
subgroup. If fewer than 24 pairs have valid exposure in both methods, do not
generalize the comparison to passage-overlapping outages. Continue collecting
the frozen cases; do not adjust the fault clock to rescue exposure.

Constraint activity and covariance-response checks are diagnostics, never
case-exclusion criteria. The engineering two-probe result already establishes
one local motion response; it is not an extra fresh statistical sample. The
original whole-transport gripper-inactivity gate remains failed and is not a
requirement of this explicitly amended interval-focused evaluation.

## Execution and retention

Physics pauses during solves. Use one BLAS/OpenMP thread and save full physics
states, observations, means/covariances, margins, plans, timing, seeds and source
identity for every case. No rendering occurs during collection. Check frozen
source/config hashes before execution and between cases. Record adapter identity.
Use a one-shot collection marker and explicit pending/started/completed/failed
ledger. Stop collection for source/data integrity failure or infrastructure
error, retain the partial output, and require an explicit recovery decision.
Do not automatically resume or rerun an incomplete attempt.

The existing controller's rejection/termination rules remain unchanged. A
scientific failure completes that case and does not cancel later seed blocks.
The 3 mm engineering admission clearance is not a new success threshold: report
it descriptively while the primary strict success uses zero penetration.
Distances cover robot/obstacle, distal robot/table and object/obstacle at physics
samples; exclude object/table support, robot/object grasp, base/table mounting,
self-collision, floor and table legs. No swept-volume or calibrated episode-risk
claim follows from these sampled margins.

Preselect the first seed pair's S2 fixed/adaptive videos, snapshots at 1.5, 4.4,
5.5 and 7 s plus final/termination state, and the earliest strict failure in
ledger order if one exists. Label synthetic sensing and offline physics-paused
execution. Keep stopped videos explicitly labeled. Produce paired endpoint
plots, time-aligned error/covariance/margin traces, coverage and sharpness plots,
and actual fault/passage timing. Avoid selecting only favourable examples.

Preparation writes the effective configuration, explicit case list, untouched
pending ledger, source snapshot, dependency versions, seed audit, storage check
and immutable hashes. The preparation utility has no robot execution action.
An execution/analysis runner must enforce these frozen rules and pass integrity,
missing-data and paired-statistic checks before this manifest is executed.
