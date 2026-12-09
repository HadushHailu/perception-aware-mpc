# Multitask fault-validation results

Exactly four combined-fault development episodes were completed, preceded by four optimizer calls and four 0.1 s counterfactual physics branches. No seeds were replaced and no episodes were repeated. The main comparison batch has not started.

| Task | Fixed covariance XY error | Adaptive covariance XY error | Fixed outcome | Adaptive outcome |
|---|---:|---:|---|---|
| Precision placement (5 mm limit) | 13.203 mm | 7.641 mm | Failed placement | Failed placement |
| Stacking (10 mm limit) | 13.370 mm | 7.708 mm | Stable stack, failed position tolerance | Passed |

These are paired results from one previously used development seed, not independent evaluation or a statistical benefit claim. Both nominal counterparts previously passed. Retain the fault failures; do not tune or replace seeds to remove them.

## Fault exposure and integrity

All four recordings show all eight outage ticks at 7.2–7.9 s during lowering, with the payload attached and both camera observations absent. Each had 12 observed noisy lowering ticks beforehand. Observations returned at 8.0 s; the shared reacquisition policy held commands for ten ticks, 7.2–8.1 s. Actual release occurred at 10.1 s. There was no camera-delay manipulation in these cases.

Every case had zero optimizer rejections and positive audited forbidden clearance (minimum 11.84 mm or greater). Both stack runs passed all 500 physics samples of final-second support stability. All four full recordings passed state reconstruction and one-step physics replay. Six focused tests passed.

## Covariance-only response

At each task's first active nominal support update, 8.4 s, multiplying only the frozen forecast covariance by four changed the maximum horizon vertical prediction by 5.478 mm (precision) and 5.476 mm (stack). Mean estimates, objective, other parameters and optimizer initialization were held fixed; the shared-vector objective difference was zero. Both solutions converged and satisfied numerical feasibility.

Applying each first command from the same recorded state for 0.1 s changed the executed payload height by only 0.0132 mm (precision) and 0.0159 mm (stack). Both branches remained clear of forbidden geometry. This passes the prespecified mechanistic threshold of 0.01 mm, but establishes only a small immediate physical response, not practical efficacy or sustained improvement.

In the full combined-fault cases, mean paired payload separation over [6,10.5) s was 3.855 mm (precision) and 3.874 mm (stack). Maximum support margins increased from approximately 5.66 mm to 6.61 mm. These full-pipeline differences include changes in estimator means; they are not covariance-only treatment effects.

## Decision

The fault-overlap and minimal motion-coupling checks passed. The current setup can expose placement failures rather than placing faults after task completion. Precision remains unsuccessful under this combined fault; stacking provides a single paired outcome difference. No broad claim about adaptation, collision probability, covariance calibration or task generalization is justified yet.

Before a main study, check nominal robustness on prespecified fresh seeds and freeze the independent paired evaluation size, conditions, task-specific outcomes and missing-data rules. Keep the precision failures as legitimate outcomes. The XY target remains an evaluation criterion rather than a chance-constrained terminal region. The demonstrated vertical-margin mechanism should not be used to explain all XY improvements.

## Analysis correction and provenance

The first exposure report incorrectly interpreted the nonempty list [None, None] as containing observations. After all four episodes completed and executed source hashes were verified, only the offline exposure analysis was corrected and regression-tested. Original report.json, exposure.json files, execution source snapshot and completion.json are retained unchanged; their exposure/gate flags are superseded by corrected_analysis.json. Physical task-success values did not change. analysis_amendment.json records old and corrected hashes; no controller or episode was rerun.

Protocol: docs/COVARIANCE_MULTITASK_FAULT_VALIDATION_V1.md. Runner: perception_mpc/experiments/run_covariance_multitask_fault_validation.py. Offline corrected analysis: perception_mpc/analysis/summarize_multitask_fault_validation.py. Full raw recordings remain in outputs/covariance_multitask_fault_validation_v1; portable evidence and source snapshots are in results/covariance_multitask_fault_validation_v1.
