# Covariance calibration study plan

**Working paper title:** An Experimental Evaluation of Covariance Calibration
in Gaussian Chance-Constrained Robotic Manipulation.

**Status:** the [estimator-only version-2 evaluation](COVARIANCE_ESTIMATOR_STUDY_V2_RESULTS.md)
and [fresh-seed manipulation evaluation](COVARIANCE_MANIPULATION_EVALUATION_RESULTS.md)
are complete. All 240 frozen robot episodes and their independent audits are
finished without tuning or replacement. This plan sets the research scope. Earlier comparative
protocols and failed Patil reconstruction results remain historical evidence;
they do not create additional experiments for this study.

The separate [safety-sensitive setup follow-up](COVARIANCE_SAFETY_SETUP_RESULTS.md)
has attempted two retired-seed nominal episodes and is not admitted. Both stop
before passage/placement; no adaptive/fault episode or fresh evaluation follows.
An opt-in consistent gripper-certificate adapter passes regression checks, but
the constrained nominal controller remains numerically unvalidated. This
follow-up does not revise, append or replace the completed study's results.

The subsequent [wider-passage payload fixture](COVARIANCE_PAYLOAD_SETUP_RESULTS.md)
completes one nominal task with zero rejected plans and 11.871 mm minimum mesh
clearance. It activates payload constraints with positive contemporaneous
gripper slack, but fails its stricter whole-transport isolation requirement
because gripper constraints bind during earlier approach. The version stops
before covariance-margin probes or faults. This is separate engineering
evidence; no new evaluation samples or adaptive-method conclusions are added.

The [v4 interval-specific amendment](COVARIANCE_MARGIN_CHECK_RESULTS.md) now
passes its two covariance-only probes and two fault checks. The larger covariance
moves the predicted payload 4.387 mm outward, and actual outages overlap passage
occupancy. Both methods complete; adaptation improves estimation but no clear
manipulation advantage is established by this one reused pair. No fresh batch
is authorized or implied by the engineering result.

The [fresh payload evaluation preparation](COVARIANCE_PAYLOAD_EVALUATION_PREPARATION.md)
now freezes 30 new paired blocks, G-F/G-A and S0/S2: 120 episodes total. Its
primary endpoint is noisy-window absolute coverage error; task success is the
application endpoint. The [separate execution is now complete](COVARIANCE_PAYLOAD_EVALUATION_RESULTS.md): all 120 episodes retained, 16,800 solves with zero rejections, and all 30 fault pairs satisfy exposure checks. Calibration improves, while strict task success remains 28/30 per method under faults. The preparation archive remains unchanged. No additional experiment is required by this plan.

The primary research question is: **Do the estimator's reported position
covariances match actual estimation errors when camera noise changes and
observations temporarily disappear, and does online noise adaptation improve
that agreement?** MPC manipulation is the downstream application test. The
contribution is a controlled empirical evaluation of covariance calibration.
Neither a new adaptive filter nor superiority over published belief-space
methods is claimed.

Calibration concerns the meaning of the reported uncertainty: for example,
nominal 95% position ellipsoids should contain the true position at approximately
that frequency across independent trials under the evaluated conditions. Their
size also matters; indiscriminately enlarging them is not the objective.
Measurement covariance R describes camera noise, while posterior covariance P
describes uncertainty in the estimated position. Adapting R is our existing
candidate mechanism; empirical coverage and error diagnostics determine whether
P is better calibrated. Learning a noise scale alone does not establish this.

The existing [paired-camera adaptation](ADAPTIVE_NOISE_SPEC.md),
[pilot results](ADAPTIVE_NOISE_RESULTS.md), and
[common controller formulation](COMMON_MODEL_SPEC.md) provide the starting
implementation. Prior results are development evidence, not evaluation samples
for this new study.

The [focused literature review scope](COVARIANCE_CALIBRATION_LITERATURE_SCOPE.md)
defines the calibration, adaptation, sensing-loss and control evidence needed
before selecting the final estimator baselines and freezing evaluation.

The [first review and baseline recommendation](COVARIANCE_CALIBRATION_REVIEW.md)
is now available. It recommends adding a development-fitted fixed R reference
and qualifying the published linear VB-AKF for the estimator-only comparison.
These additions are now [implemented and engineering-qualified](COVARIANCE_ESTIMATOR_QUALIFICATION.md),
and evaluated under the separate [version-2 amendment](COVARIANCE_ESTIMATOR_STUDY_V2.md).
It replaces 1,800 two-filter evaluations with 3,600 four-filter evaluations on
the same 900-stream budget, with zero robot episodes. The downstream four-
pipeline evaluation budget was unchanged and has now been completed. The original companion planning
manifest is preserved as history; the immutable version-2 receipt controls the
estimator results. The primary contrast was retained and metrics frozen before
fresh data collection.

The [Franka setup engineering milestone](COVARIANCE_CALIBRATION_SETUP.md) now
passes one stationary fixture check and explicit zero-delay S0/S1/S2 sensor
wiring. Saved views, public/evaluator configuration separation and provenance
are available. This milestone contains zero MPC calls and zero manipulation
episodes at that milestone. The subsequent [finite manipulation admission](COVARIANCE_MANIPULATION_ADMISSION_RESULTS.md)
now passes all twelve retired-seed cases, with zero optimizer rejections and no
solver, geometry or estimator-parameter changes. Fault-window estimation and
planning margins change, but task outcomes show no benefit in this block.
The [admission protocol](COVARIANCE_MANIPULATION_ADMISSION_V1.md) and receipt
cover that gate only; the separate fresh 240-episode evaluation is now complete.

The separate [fresh-seed preparation](COVARIANCE_MANIPULATION_STUDY_V1_PREPARATION.md)
now freezes twenty audited pairs, all 240 cases, balanced order, endpoints,
analysis implementation and source/config snapshots. Twenty-one targeted
checks pass. That preparation started zero robot episodes and zero MPC calls.
The later [frozen evaluation](COVARIANCE_MANIPULATION_EVALUATION_RESULTS.md)
retains all 240 outcomes. Adaptation improves fault-window estimation but leaves
conservative covariance and no demonstrated strict-task benefit. Every method
has 18/20 strict successes per condition; the physical failures precede the
noise change, and all outages follow passage exit. These sensitivity limits
are retained rather than repaired with additional runs.

The separate estimator milestone contains 264 development/qualification filter
evaluations and twelve replays of existing stationary camera streams. All four
estimators pass the bounded engineering checks. This is not the planned fresh
evaluation and contributes zero robot episodes. Qualification seeds and streams
must be retired from final evaluation.

## Research questions and hypotheses

1. Does adaptive measurement covariance reduce overconfidence during an
   unannounced increase in noise, while retaining useful estimation accuracy?
2. During an outage and subsequent reacquisition, how do estimation errors,
   uncertainty and control holds evolve?
3. As a secondary application question, does improved calibration change task
   completion, placement or physical clearance, or primarily change the
   reported uncertainty and planning margins?

Improved calibration need not improve task performance. Smaller NEES is not
automatically better: covariance inflation can produce conservative uncertainty
without better estimates. Evaluate coverage, covariance sharpness and position
error together. A result showing little control benefit is retained.

## Platform and scope

Use one fixed-base Franka Panda in MuJoCo, one table, one already-grasped object,
two known static passage obstacles, and one placement target. Use the existing
180 mm passage and reference. The grasp has an unknown positional offset;
the simulation starts with the object attached, so grasp acquisition is outside
the experiment. Keep process and motion-covariance models fixed.

The wrist and overview cameras provide synthetic pose measurements, with
independent errors and a shared hidden variance multiplier. Their camera assets
do not constitute image-based RGB-D perception. The adaptive estimator learns
only this common scalar; shared bias, correlated noise and camera-specific
faults are outside the present noise model.

Use the existing 100 ms command period, three-step prediction horizon, 18 s task
timeout, 10 mm XY placement tolerance and configured settling/Z criteria. The
Gaussian mode retains the existing 0.05 risk-allocation parameter for its local
surrogate constraints. It does not specify an episode-level collision bound.
Retain the current optimizer settings, including the 400-iteration and five
CPU-second call limits. Record numerical tolerances and all effective inherited
settings before admission.

Physics pauses during optimization. Runtime is an offline implementation
measurement; this study does not establish real-time execution. Defer joint
belief optimization, viewpoint planning, mobile robots, camera delay, dynamic
obstacles, contact-rich grasping, new optimizer development and published
controller reconstruction.

## Four comparison pipelines

The primary estimator comparison is fixed versus adaptive noise estimation on
identical observation streams. The following four pipelines provide downstream
control validation; their purpose is not to rank MPC families.

| ID | Planning mode | Measurement-noise setting | Purpose |
| --- | --- | --- | --- |
| D-F | Existing deterministic MPC | Fixed nominal covariance | Mean-planning reference |
| D-A | Same deterministic MPC | Adaptive covariance | Effect of changed filtering with deterministic planning |
| G-F | Existing frozen Gaussian MPC | Fixed nominal covariance | Main Gaussian reference |
| G-A | Same frozen Gaussian MPC | Adaptive covariance | Main calibration treatment |

All use the same current estimator structure, nominal model, geometry,
initialization, reference, actuator limits, observation-loss hold, three-frame
reacquisition rule and release/continuation policy. Adaptive settings remain
rate 0.2 with variance multiplier bounds [1,100]. A missing or single-camera
capture holds the last learned scale. Both mean estimates and covariances can
change when adaptation is enabled.

G-F and G-A propagate a horizon covariance forecast at every control update,
then hold that forecast fixed during each motion solve. Gaussian future feedback
is fixed; no feedback gains or belief trajectory are jointly optimized. G-A
uses the current learned noise scale in filtering and the future measurement
model. Neither receives future fault schedules or evaluator truth.

The deterministic/Gaussian comparison uses the existing matched implementation.
Its differences include predictive uncertainty costs and backoffs, rather than
backoffs alone. The four groups distinguish whether the adaptation effect
changes with planning mode; they do not identify a pure causal contribution of
chance margins independently of all other uncertainty terms.

## Three sensing conditions

All times are simulated capture time. Delivery delay is explicitly zero in
every condition; implement named settings rather than inheriting the previous
`combined` scenario, which also enables delay.

| Condition | Camera standard deviation | Scheduled outage |
| --- | --- | --- |
| S0 nominal | Nominal public geometric model | None |
| S1 increased noise | 4 times nominal during [4,7) s | None |
| S2 increased noise and outage | Same as S1 | Both cameras absent during [5,6.2) s |

A fourfold standard-deviation increase is a sixteenfold variance increase.
Return to nominal noise at 7 s. The filter is not told the multiplier or the
change times. Natural field-of-view misses and scheduled outages must be logged
separately. No external force disturbance is injected.

## Ordered work and finite budgets

The version-2 estimator-first amendment completes the diagnostic independently
of robot admission. The sequence below retains the downstream preparation and
admission requirements; its original two-filter diagnostic count is historical.

| Phase | Work | Completion criterion |
| --- | --- | --- |
| 1 | Audit existing code, observations, uncertainty use and old recordings; produce a focused literature/contribution statement | Four groups and three conditions map to actual settings; logging and claim limits are explicit |
| 2 | Add the factorial runner, explicit zero-delay scenarios and analysis logging; exercise unit and identical-observation replay checks | Source/config parity, truth separation, adaptation and metrics verified without a new solver |
| 3 | Complete at most 12 full-task admission episodes on one retired seed pair: four groups by three conditions | Nominal operation and physical fixture admitted; fault outcomes and exposure accounted for |
| 4 | Freeze sources, effective settings, disjoint seeds, case order, endpoints, statistics and media selection | Execution receipt exists before fresh evaluation |
| 5 | Run one estimator diagnostic and one closed-loop evaluation batch | Every scheduled case has an outcome or explicit unattempted status |
| 6 | Audit, analyze and produce figures, videos and paper | Claims follow the complete results, including negative outcomes |

Phase 1 uses the existing artifacts first. Phase 2 adds harness/analysis support
and small configuration switches, without adding an MPC algorithm.

For Phase 3, use retired grasp/sensor seeds 901/1001, never evaluation seeds.
Run full tasks rather than a short initialization gate. All four nominal cases
must complete with no optimizer rejection and at least 1 mm sampled clearance
to the declared forbidden geometry pairs. Identify intentional support/grasp
contacts in the allowlist. Record the legacy 0.5 mm contact threshold alongside
raw signed distances so shallow forbidden overlap is not hidden.

Fault admission cases verify schedules, finite state/covariance, full logging,
fallbacks and valid termination. A method failing because of the sensing fault
is a legitimate outcome, not a reason to tune until it succeeds. A structural
failure before fault exposure must be distinguished from fault robustness.
Require full hold/transfer/release recording and audit actual mesh geometry;
optimizer proxies alone cannot admit physical clearance.

The currently proposed evaluation budget, before the literature-driven estimator
amendment, is:

- **Estimator diagnostic:** 300 independent seed blocks, each reused across the
  three sensing conditions. Fixed and adaptive filters receive identical
  observations in each block/condition. This is 900 streams and 1,800 filter
  evaluations, not robot episodes. Reuse the existing 12 s, 100 ms synthetic
  grasp-walk diagnostic, with fresh seeds and matched process diffusion.
- **Closed-loop evaluation:** 20 independent grasp/sensor seed pairs, four
  pipelines, three conditions: **240 manipulation episodes**. Each pair is a
  statistical block shared across conditions and pipelines. Rotate pipeline
  order deterministically across blocks; freeze the complete case schedule.

Admission has a maximum of 12 robot episodes and evaluation has 240; no extra
risk sweeps, geometries, fault levels or controllers are appended. Select and
audit new seed lists after admission, before evaluation. Scan historical
configs/manifests/results for prior use. Preserve all earlier development runs
and do not pool them with these evaluation samples.

Twenty independent episodes per pipeline/condition give a bounded study of
continuous outcomes and paired task differences, not a rare-collision
validation. For example, zero failures in 20 independent episodes still gives
an approximately 13.9% one-sided 95% binomial upper bound. Do not increase the
sample size after inspecting outcomes merely to obtain significance.

## Metrics and analysis

The primary estimation contrast is adaptive minus fixed **absolute 95% coverage
error**, |observed coverage - 0.95|, in S2 during [4,7) s on the identical-stream
synthetic diagnostic. Compute each seed's coverage before forming the paired
contrast. This captures both overconfidence and excess conservatism.

The secondary application contrast is G-A minus G-F strict physical task-success rate
in S2. Strict success requires completion, 10 mm XY placement, existing settling
and Z criteria, valid passage traversal, and no sampled forbidden penetration.
Report the legacy contact-based success separately. Numerical reliability and
offline compute-budget compliance are separate endpoints.

| Category | Recorded measurements |
| --- | --- |
| Estimation | Held-object 3D position RMS error; NEES; 50/80/90/95/99% ellipsoid coverage; log determinant of covariance and Gaussian negative log likelihood |
| Adaptation | Learned variance scale; paired-capture count; time to respond after noise onset; scale holds during missing/single-camera captures |
| Planning | Current and predicted covariance; Gaussian margins; constraint slack and activity; solver acceptance/rejections; observation holds and reacquisition |
| Physical task | Strict/legacy success; placement error; whole-arm/object forbidden clearance; contacts/penetration; completion time; failure cause and fault exposure |
| Computation | Build/compilation time; per-episode median/p95 optimizer and full-update wall times; fraction above the 100 ms configured period |

Use a 3D error with covariance in the same frame and at the same timestamp for
NEES, e^T P^-1 e. The nominal Gaussian consistency reference is 3; report low as
well as high values. Singular, nonfinite or invalid covariance is an explicit
diagnostic failure, not silently repaired by scoring-time inflation.

For synthetic streams, exclude [0,1) s initialization and summarize baseline
[1,4), degradation [4,7), outage [5,6.2), and recovery [7,12) s. For manipulation,
use the same baseline/degradation/outage windows and recovery [7,8.5) s only
while held. Log actual coverage of each window and release time. Frames after
release do not evaluate the held-grasp filter.

Closed-loop observations can differ because actions differ. Identical noise
seed indexing and initial states establish pairing, not identical observations.
Use the synthetic diagnostic and saved-observation replay to isolate filtering.
Compare paired per-episode outcomes for control. Counterfactual Gaussian margins
on a shared recorded nominal motion may explain covariance sensitivity without
another optimizer or robot episode; keep the mean/geometry fixed for that check.

Recompute metrics from raw logs. Resample entire seed blocks for 95% confidence
intervals using 10,000 paired bootstrap draws, preserving all conditions/methods
within each selected block. Time samples and optimizer calls are correlated
observations, not independent trials. Report paired binary counts and marginal
binomial intervals for success; do not use a zero-width bootstrap interval from
all-success data as evidence of certainty. Other contrasts and the factorial
interaction are secondary; no uncorrected collection of significance tests.

Report placement error among completed episodes together with the completion
denominator. Do not rank an early-terminated trajectory as safer or more accurate
because it contains fewer difficult samples. Calibration metrics from incomplete
closed-loop windows are descriptive with exposure counts; the primary complete
window calibration comparison comes from independent synthetic streams.

Log constraint activity using the existing 1 mm slack threshold. If Gaussian
constraints are inactive and task outcomes match, report that limited control
sensitivity. Do not redesign the scene after seeing the winner.

## Stopping rules

Source changes, malformed data, invalid geometry or harness faults stop the
affected phase and preserve its output. No failed scientific result is rerun
to replace it with a success. Infrastructure interruptions may resume unfinished
work only with matching frozen inputs and a recovery record.

If nominal full-task admission requires a new solver or substantial geometry
development, stop the manipulation extension and return a scope decision; do
not resume the Patil repair project. Do not spend the 240-episode budget on an
unadmitted setup. A failure to show an advantage is a result, not a trigger for
more tuning, new seed pairs or more scenarios.

## Figures, media and paper outputs

Produce four figure groups: the setup and information flow; calibration/error/
scale evolution with fault windows; paired manipulation outcomes and clearance;
and runtime, constraint activity and numerical failures. Include every pipeline
and condition in the tables and full-data plots.

Render one four-panel S2 video using the first prelisted evaluation seed pair,
with identical camera views and playback speed. Show simulated time, fault
state, estimation uncertainty and controller holds. Label paused-physics replay;
an evaluator truth overlay must be visually distinct. Preserve early termination
visibly. An additional failure clip uses the earliest failing case in the frozen
manifest order, if one exists. Use pre-noise, outage, reacquisition and final
placement frames from the same preselected case for still images.

Deliver the source/config snapshots and hashes, full case ledger, raw estimator/
optimizer/physics logs, independent audit, paired analysis, figures, videos and
a short IEEE-style paper. Its sections cover the question and related work,
fixed/adaptive uncertainty pipeline, matched experimental design, calibration
and control results, and limits. The central conclusion concerns covariance
calibration. Manipulation results show its practical consequences and must
distinguish better uncertainty estimates from better manipulation.

Adaptive covariance estimation has established antecedents, including redundant
measurement-based estimation in [Ge et al., Sensors 2019](https://www.mdpi.com/1424-8220/19/6/1371).
Our scalar paired-camera update is not that complete UKF algorithm. The focused
literature task is to establish what this controlled manipulation evaluation
adds, using a small primary-source set; it does not require recreating those
controllers. Exact coverage of all camera fault types is outside this study.

## Immediate next deliverable

- [x] Produce the focused review, evidence matrix and bounded baseline
  recommendation; detailed Piché test assumptions remain unverified.
- [x] Implement the common estimator interface and bounded VB-AKF qualification,
  including camera covariance frames, missing measurements, priors and iteration
  limits. One published estimator candidate passes equation and interface
  checks; the separate frozen diagnostic amendment was subsequently completed.
- [x] Freeze the four-estimator diagnostic amendment, development data rules
  and complete information-timing/metric conventions before fresh evaluation.
- [x] Complete one 900-stream estimator evaluation, paired analysis, figures
  and independent audit; preserve all outcomes without tuning or extra seeds.
- [x] Audit old recordings for available covariance, errors, margins, physical
  clearance and fault exposure; identify only missing logging fields.
- [x] Prepare D-F, D-A, G-F and G-A mode/adaptation configuration mappings.
- [x] Verify instantiated controller parity, motion-model inputs and logging
  against those mappings before full-task admission.
- [x] Specify zero-delay S0/S1/S2 settings and validate schedule parity at a
  frozen fixture pose. Trajectory-dependent exposure remains to be audited.
- [x] Produce the admission checklist and a missing-data/geometry report.
- [x] Complete the bounded twelve-case manipulation admission and independent
  physics, posterior-score and outage-propagation audits; preserve all results.
- [x] Freeze twenty fresh paired seed blocks, the 240-case order, endpoints,
  analysis, variance bins, media selection and source/configuration snapshots.
- [x] Execute the 240-case budget once; retain scientific failures without
  tuning, replacement, additional seeds or rendering during collection.
- [x] Complete paired inference, independent audit, calibration/physical figures,
  preselected comparison/failure videos and a compact reanalysis archive.

The finite study is complete. Next is paper synthesis using the estimator and
robot results, with the observed control null result and design limits explicit;
no additional experiments are implied. The companion
[planning manifest](../configs/covariance_calibration_study_v1.json) records the
finite design and execution lock; it is not an executable frozen run protocol.
