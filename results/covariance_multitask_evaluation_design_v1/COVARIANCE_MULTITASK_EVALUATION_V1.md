# Independent three-task covariance evaluation: design v1

## Research question and claims
When does online measurement covariance adaptation provide trustworthy held-payload position uncertainty under changing camera noise and outages, and when does that improve manipulation? Compare G-F with G-A; all controller geometry, references, thresholds and other estimator settings remain identical. This is a fixed-base MuJoCo study with ideal initial grasp and an offline computation regime. It does not establish real-time operation, real-camera robustness, general grasping, calibrated collision probabilities, or superiority over external published controllers.

This is a design freeze, conditional on readiness, analysis validation and storage admission. It is not an execution authorization token or a statement that evaluation has started. Do not repair failed development tasks by silently weakening this design. Any substantive change requires a new dated design version before independent seeds are run.

## Factor matrix and independent units
Use 30 independent paired seed blocks. Each block contains all 16 cells below, sharing the declared hidden-grasp and standard-noise draws across methods/conditions. Seed blocks are independent; ticks, camera frames and physics samples are not independent trials. Do not reuse any earlier development or evaluation seeds.

| Task | Conditions | Methods | Episodes |
|---|---|---|---:|
| Passage transport | Nominal, noise-only, outage-only, combined | G-F, G-A | 240 |
| Precision placement | Nominal, combined | G-F, G-A | 120 |
| Stacking | Nominal, combined | G-F, G-A | 120 |

Total: 480 episodes. The isolated sensing-condition analysis is limited to passage; do not claim noise/outage interactions are isolated for the added tasks. Camera delay is zero and is outside this experiment.

Grasp seeds: 792000000–792000029. Sensor seeds: 792000100–792000129. Rotate task order by block; rotate conditions within task and method order deterministically from block/task/condition indices. Save the complete case list before launch. Use the exact frozen effective settings from completed multitask setup v1 unless a later explicitly versioned design supersedes this one.

## Size rationale
This is a precision-oriented comparative evaluation, not a powered test of small success-rate changes. In the historical 30-pair passage combined-fault dataset, the paired difference in absolute 95% coverage error had SD 0.17990345. A planning t approximation with 30 pairs and Bonferroni protection across three task contrasts gives a half-width of about 0.08346 (8.35 percentage points), below the 0.10 planning target. This historical variance is not guaranteed to transfer to precision or stacking. Freeze n=30 without optional increases; report wider intervals if observed variability is greater. Success differences can remain inconclusive with 30 pairs. Do not interpret lack of significance as equivalence.

## Primary estimation outcomes
For each task separately, compare G-A minus G-F in each seed's absolute 95% world-position ellipsoid coverage error under combined faults. Negative values favor adaptation. Use the held-payload [1.5,7.0) s window for passage and [6.0,9.0) s for the added tasks, at 0.1 s ticks. Require every expected tick and attachment throughout the window in both methods. Only evaluator code reads simulator truth. Compute e^T P^-1 e against the chi-square threshold with three degrees of freedom, using the recorded posterior covariance including the declared encoder floor.

Use paired seed-block bootstrap with 10,000 draws, fixed seed 892000001. Preserve the entire task/condition/method block when resampling. Report 98.3333% percentile intervals for the three primary contrasts (Bonferroni family protection), with the finite-sample approximate nature of bootstrap intervals stated. Report each task separately, not a pooled task-time average. Do not infer success or safety from calibration alone.

Require at least 24 complete paired windows per task for its primary complete-case result. Show all scheduled cases and reasons for missingness. Add all-30-pair worst-case bounds using each missing absolute coverage error in [0,0.95]. If fewer than 24 complete pairs remain, mark that primary contrast unevaluable and show only missingness, available descriptive data and bounds. Do not replace seeds or impute favorable values.

## Secondary outcomes and diagnostics
Report 50/80/90/95/99% coverage, NEES, RMSE, ellipsoid volume, Gaussian log score, axiswise standardized error, empirical covariance versus reported covariance, uncertainty recovery, and calibration/sharpness trade-offs. Separate lift, transport, lowering, outage and recovery. Recovery in added tasks after noise ends can be post-release; never score that as held grasp-offset calibration. Report estimator age, missing observations and pause duration.

Application outcomes: all-case strict physical task success, completion, placement error, minimum forbidden clearance, solver rejections, and computation time. Passage additionally uses minimum carried-payload/wall clearance during actual traversal. Precision requires the existing 5 mm center tolerance and full oriented-footprint containment. Stacking uses the existing 10 mm center tolerance plus actual support contact, footprint/height, base movement/tilt, settled speeds and every physics sample in the final-second stability interval. Report stable-but-off-target stacks separately from collapse.

Use paired binary difference intervals retaining uncertainty for zero discordances; report fixed/adaptive discordance counts and all-case denominators. Use paired seed bootstrap for continuous secondary contrasts and label 95% intervals descriptive. Placement comparisons among completed pairs are conditional; always show termination/missingness and success among all 30 pairs. No secondary superiority claim based on uncorrected scanning of tasks, metrics or windows.

For every fault case verify actual overlap with motion phase and attachment. Report non-exposed cases in the full analysis; any exposed-only sensitivity result must show selection counts and must not replace the all-case result. Inspect estimated covariance -> margins -> commands -> executed motion -> task outcome. Full-pipeline differences include changed means. Retained covariance-only probes support a narrow mechanism claim, not an explanation for all placement gains.

## Execution and stopping
Launch only after the fresh-seed nominal readiness screen passes, offline scoring is tested on retained cases, sources/runtime/effective settings and ordered cases are checksummed, and storage admission passes. Lock source snapshots before the first independent case. No controller or geometry edits, retries, optional sample-size changes, or interim significance stopping. Continue through scientific failures. Stop on corrupted/nonfinite data, execution exceptions, source drift, or storage reserve violation; retain the incomplete ledger and do not silently resume or replace cases.

Preserve every episode losslessly, including failures. The uncompressed study will not fit current free space with reserve. Before launch, qualify byte-verified compressed per-episode archival and enforce an 8 GB free reserve with a whole-study capacity estimate. Never delete an original until its archive has been verified byte-for-byte. Archive capacity qualification and analysis/runner validation remain execution gates, not experimental factors.

## Media and reporting
Use block 0 for the primary synchronized videos, showing all methods and declared conditions, without choosing the best-looking trial. Also show the first failure by case order, explicitly labeled. Use identical cameras, scales and playback speed, with simulation time and holds visible. Scientific figures: task layouts; all-seed phase-colored trajectories; coverage versus nominal level; sharpness and NEES over fault/recovery; paired calibration and application outcomes; constraint/motion traces; failure taxonomy. Keep the paper's prior exploratory and development findings distinct from this independent evaluation.
