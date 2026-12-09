# Fresh paired covariance calibration and manipulation results

All 120 frozen cases across 30 fresh paired seed blocks have been retained and analyzed. The study compares Gaussian MPC with fixed (G-F) versus paired-camera adaptive (G-A) measurement covariance under nominal sensing (S0) and combined noise/outage (S2). This evaluation uses the wider passage and protruding payload; it remains distinct from the earlier 240-case study.

**Conclusion:** adaptation improves position estimation and the prespecified coverage-error endpoint under sensing faults, but this evaluation does not demonstrate improved manipulation success or placement accuracy.

## Primary calibration result

The primary S2 adaptive-minus-fixed difference in mean per-seed absolute 95% coverage error is **-65.424 [-71.333, -58.758] percentage points** (95% paired bootstrap interval). Negative values favour adaptation on this endpoint. There are 30/30 eligible complete pairs; the prespecified minimum-24-pair rule passes. The full-pair missing-outcome identification bounds are [-65.424, -65.424] percentage points. These bounds are not confidence intervals.

| S2 window | Method | Position RMSE (mm) | Observed 95% coverage | Mean NEES | Mean 95% volume (mm³) |
|---|---|---:|---:|---:|---:|
| baseline | G-F | 1.789 | 100.000% | 2.110 | 191.655 |
| baseline | G-A | 1.790 | 100.000% | 1.960 | 210.959 |
| noise | G-F | 5.535 | 23.576% | 21.240 | 170.051 |
| noise | G-A | 2.693 | 98.182% | 2.290 | 553.956 |
| outage | G-F | 5.940 | 18.333% | 20.492 | 222.004 |
| outage | G-A | 2.828 | 96.667% | 2.202 | 662.764 |
| recovery | G-F | 3.336 | 65.111% | 8.170 | 149.645 |
| recovery | G-A | 2.354 | 99.556% | 1.611 | 589.081 |

The noise window is [1.5,7) s, outage [4.4,5.2), baseline [1,1.5), and recovery [7,8.5). RMSE uses equal weight per seed. Updates within each episode are temporally dependent; all inference resamples whole seed blocks. Partial windows remain in the raw evidence and are excluded only from complete-window contrasts, with counts and missing-outcome bounds reported.

Coverage must be read alongside sharpness and multilevel coverage. An observed 100% coverage or a degenerate bootstrap interval does not prove exact calibration or population certainty. Adapting R does not by itself calibrate posterior P. In the noisy window, adaptive 50% ellipsoids cover 63.6% of observations and adaptive 95% ellipsoids cover 98.2%; the average uncertainty remains conservative. The larger ellipsoid volume (554 versus 170 mm³) must be considered alongside the lower estimation error.

## Manipulation outcomes

The all-case S2 adaptive-minus-fixed strict success difference is **0.000 [-13.590, 13.590] percentage points**, using conservative paired discordance bounds. Matching observed outcomes do not establish equivalence.

| Condition | Method | Strict successes | Completed | Optimizer rejections | Valid exposure |
|---|---|---:|---:|---:|---:|
| S0 | G-F | 27/30 | 30/30 | 0 | 30/30 |
| S0 | G-A | 27/30 | 30/30 | 0 | 30/30 |
| S2 | G-F | 28/30 | 30/30 | 0 | 30/30 |
| S2 | G-A | 28/30 | 30/30 | 0 | 30/30 |

S0 exposure is vacuously valid because no scheduled fault applies. Strict success requires completed/settled placement, valid traversal, existing contact criteria and nonnegative minimum forbidden native mesh clearance. The 3 mm engineering admission threshold is not substituted for the prespecified zero-penetration evaluation endpoint.

| S2 adaptive-minus-fixed secondary contrast | Estimate [95% descriptive interval] |
|---|---:|
| Placement XY error, completed pairs (mm) | -0.006 [-0.073, 0.058] |
| Minimum clearance, completed pairs (mm) | 0.002 [-0.007, 0.014] |
| Duration, completed pairs (s) | 0.000 [0.000, 0.000] |
| Noisy-window position RMSE (mm) | -2.842 [-3.179, -2.466] |

Both methods meet actual fault exposure criteria in 30/30 pairs. The prespecified minimum-24 exposure requirement passes. Cases with missed exposure or early failure remain in all-case task success. The exposed-only sensitivity is observationally selected by controller behaviour and cannot replace the full comparison.

## Failures and diagnostic scope

There are 10 strict failures, 0 negative-clearance episodes, and 0 incomplete episodes. All are retained without retries or seed replacement. Every strict failure is a placement miss: blocks 8 and 14 fail for both methods in both conditions (about 46.7 and 53.4 mm XY error), and block 24 fails for both methods only in S0 (10.125 mm against the 10 mm threshold). The cause of these placement misses has not been independently isolated. The minimum sampled forbidden-geometry clearance across all cases is 7.375 mm.


The prior two-solve mechanism check established a local 4.387 mm outward planned-motion response to fourfold object covariance. It is supporting engineering evidence, not a fresh evaluation sample. The earlier whole-transport gripper-inactivity gate remains failed; the prospectively amended study assesses a payload-active interval.

## Verification and limitations

Collection used 16800 optimizer calls with 0 rejections. Every retained case passed state/physics replay and sensor/posterior checks. The final audit checked 17400 posterior updates and 870000 physics transitions (replay performed during collection); independently recomputed NEES differs by at most 0. Source and prior archive integrity checks pass.

Independent native-CCD distances are sampled at physics states for robot/obstacle, distal robot/table and object/obstacle pairs. Object/table support, robot/object grasp, base/table mounting, self-collision, floor and table legs are excluded. Positive sampled distance is not a swept-volume or calibrated episode-collision guarantee. The payload is ideally welded; physical grasping is not evaluated. Synthetic pose observations are used; rendered camera images are illustrative. Physics pauses during solves, so runtime summaries do not establish real-time execution.

The sample size is a fixed resource-limited design, not a powered rare-failure or equivalence trial. Secondary intervals are descriptive. No general superiority over published belief-space controllers or new-estimator contribution is claimed.

## Artifacts

Protocol: `COVARIANCE_PAYLOAD_EVALUATION_V1.md`. Immutable preparation archive: `results/covariance_payload_evaluation_v1/`. Original execution data: `outputs/covariance_payload_evaluation_run_v1/`. Completed curated archive: `results/covariance_payload_evaluation_complete_v1/`. It retains analysis inputs, source snapshots, independent audit, figures and preselected videos; original full physics recordings remain in local outputs.

Preparation SHA-256: `bffebbc3f632dba8d4ad6dc89c6a8e9727a75d7e0b96fa7d84ceb48e3027fe01`. Execution freeze SHA-256: `8df6554455ee54574f93183f0bcb98b4edc4a70d3b5bb9e8f069855ca878ae41`.

Figures and media are in the completed archive: `figures/` contains four PNG/SVG analyses; `media/` contains the first S2 fixed/adaptive pair and earliest strict failure, with snapshots and fully decoded replay videos. These are selected by the frozen rule, not by visual outcome.
