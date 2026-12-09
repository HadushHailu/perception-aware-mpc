# Independent multitask evaluation: primary and application results

All 480 scheduled episodes completed; all archive SHA256 hashes and recorded physics replay checks verified. No new episodes were run.

G-F = fixed measurement covariance; G-A = online adaptation. Negative primary differences favor adaptation. Intervals are approximate 98.3333% paired block-bootstrap percentile intervals (10,000 draws; seed 892000001), protecting three primary contrasts. Secondary intervals are descriptive.

| Task | Complete pairs | G-F absolute coverage error | G-A absolute coverage error | A−F (percentage points) | Adjusted interval (pp) |
|---|---:|---:|---:|---:|---|
| passage | 29 | 71.24% | 4.81% | -66.43 | [-73.17, -59.37] |
| precision | 30 | 64.89% | 5.00% | -59.89 | [-69.67, -49.22] |
| stack | 30 | 64.89% | 5.00% | -59.89 | [-69.67, -49.22] |

## All-case strict protocol success

Includes task success, zero optimizer rejections, nonnegative forbidden clearance, and final-second stack score where applicable. It is stricter than merely completing the motion. Binary intervals use conservative simultaneous Clopper–Pearson discordance bounds and retain uncertainty with zero discordances.

| Task | Condition | G-F /30 | G-A /30 | A−F pp | 95% interval pp | A-only / F-only success |
|---|---|---:|---:|---:|---|---|
| passage | nominal | 28 | 28 | 0.0 | [-13.6, 13.6] | 0 / 0 |
| passage | noise_only | 28 | 28 | 0.0 | [-13.6, 13.6] | 0 / 0 |
| passage | outage_only | 28 | 28 | 0.0 | [-13.6, 13.6] | 0 / 0 |
| passage | combined | 27 | 27 | 0.0 | [-13.6, 13.6] | 0 / 0 |
| precision | nominal | 25 | 23 | -6.7 | [-24.5, 13.0] | 0 / 2 |
| precision | combined | 6 | 18 | 40.0 | [3.9, 64.9] | 13 / 1 |
| stack | nominal | 29 | 29 | 0.0 | [-13.6, 13.6] | 0 / 0 |
| stack | combined | 24 | 28 | 13.3 | [-10.5, 33.3] | 4 / 0 |

## Missingness and failures

Incomplete calibration windows: 8. Full case identifiers and failure records are in analysis.json. All-30 missingness bounds are bounds on the sample mean difference, not confidence intervals.
- passage: all-30 missingness bounds [-0.6737878787878787, -0.6104545454545455]; primary evaluable: True.
- precision: all-30 missingness bounds [-0.5988888888888887, -0.5988888888888887]; primary evaluable: True.
- stack: all-30 missingness bounds [-0.5988888888888887, -0.5988888888888887]; primary evaluable: True.

Scientific failures: 76; incomplete motions: 8; recorded collisions across all episodes: 0.

## Limits

Frozen primary and aggregate application analysis. Phasewise raw-recording diagnostics, exposure audit, trajectories and media remain separate follow-up analyses.

This fixed-base MuJoCo study uses an ideal initial grasp, synthetic sensing faults and offline closed-loop computation. It does not demonstrate real-time feasibility, real-camera robustness, calibrated collision probabilities, equivalence, or superiority to external published controllers. Better coverage error alone does not prove trustworthy uncertainty; inspect coverage levels, sharpness and log scores. Do not treat incomplete episodes as successful safety demonstrations.

## Interpretation

Under combined faults, adaptation reduces absolute 95% coverage error in all three tasks, with every adjusted primary interval below zero. Passage has 29 complete pairs; its all-30 worst-case missingness bounds also remain negative.

This is correction of severe undercoverage toward conservative uncertainty, not exact calibration. Adaptive empirical 95% coverage is 99.81% for passage and 100% for precision and stacking. The adaptive ellipsoids are larger; RMSE and Gaussian negative log score also improve descriptively.

Combined-fault precision success increases from 6/30 to 18/30 (+40 percentage points; descriptive conservative 95% interval +3.9 to +64.9). This is a secondary result, not a multiplicity-adjusted primary success claim. Passage has no observed success change (27/30 each), which does not establish equivalence. Stacking increases from 24/30 to 28/30, but its interval includes zero.

Nominal precision success decreases from 25/30 to 23/30; no universal benefit is established. Precision and stacking share seeds and similar held-motion/sensing windows: their identical primary coverage-error values are not independent replications. Their NEES, RMSE and volume differ slightly.

Failure taxonomy: 48 precision placement failures; 10 stack placement failures; 8 passage placement failures; 8 passage early optimizer stops; 2 passage episodes placed successfully but failed the strict protocol because of optimizer rejections. These categories total 76. No recorded collisions occurred, but early stops preclude a general safety claim.

Of the 10 failed stack placements, 6 pass the final-second stability score and 4 fail it. A failed composite stability score alone does not establish collapse; raw support/contact diagnostics are needed for that distinction.

The present evidence supports task-dependent application benefit from the full adaptive pipeline. It does not isolate covariance margins from changed mean estimates. Full phasewise/exposure and mechanism analysis remains required before final paper claims.
