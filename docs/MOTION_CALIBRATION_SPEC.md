# Tool-motion covariance calibration diagnostic, v1

This implements the next step after hidden-grasp prediction: measure command
tracking prediction error independently of object sensing, fit its second
moment, and evaluate a frozen model on fresh trials. MPC and prediction means
remain unchanged. The original v1 results and source snapshots are preserved.

## Splits fixed before execution

`configs/motion_calibration_config.json` defines three disjoint sets:

| Split | Grasp seeds | Script time scales | Purpose |
|---|---|---|---|
| Fit | 301–304 | 0.9, 1.1 | Estimate tool-error matrix shapes |
| Calibration | 311–314 | 0.85, 1.15 | Estimate empirical coverage inflation |
| Validation | 321–324 | 0.75, 1.05 | Frozen-model evaluation only |

Eight trajectories per split, 24 total. Validation camera seeds are 421–424,
paired with the four grasp seeds. Both validation speeds differ from fit and
calibration speeds. All use the same geometric path; generalization to new paths,
loads, disturbances and MPC commands is not established. Grasp distribution,
sensing conditions, horizon lengths and physics follow grasp_prediction_config.
No force disturbance is applied and no trial is discarded based on performance.

## Tool-error measurement and model

At each origin, predict the tool transform from current encoder FK and the
known future command schedule, anchoring planned motion at current measured
tool pose. At 0.1, 0.3 and 0.6 s, compare the position prediction with the later
encoder-derived tool position. Express residuals in the origin tool axes.
Future encoders are offline calibration targets, never inference inputs.

Fit an uncentered second moment E[e e^T] plus a 0.5 mm isotropic floor. Retaining
bias in this matrix avoids falsely treating persistent error as zero. Estimate
separate matrices by horizon and planned translation magnitude: below 20 mm,
20–60 mm, and at least 60 mm. These features use only current tool pose and
planned motion. Bins with fewer than 40 fit or calibration samples use a pooled
matrix for that horizon; reject unsupported horizons instead of extrapolating.

On the independent calibration split, multiply each matrix by max(1, empirical
95th percentile Mahalanobis score / chi-square(3,0.95)). Use the higher quantile.
This empirical adjustment is not a conformal or Gaussian safety guarantee:
adjacent origins are correlated. Freeze the model before simulating validation.
Do not refit or change bins/floors after inspecting validation results.

At inference, rotate the fitted covariance into world axes and add it to the
existing grasp-estimation covariance and 0.5 mm encoder floor. The previous
predictor adds a fixed 3 mm floor at positive horizons. Both share identical
means, measurements, and estimator states; only forecast covariance changes.
At horizon zero both retain the same original encoder floor, so camera-noise
inconsistency is not repaired by this motion model.

## Evaluation and separation of errors

First score the tool model alone for each split/horizon/motion bin: position
RMSE, bias, 95% coverage and ellipsoid size. On validation, replay nominal, delay,
noise, dropout and combined cameras. Compare fixed-floor and calibrated grasp
predictors for RMSE, coverage, and mean covariance trace; also retain CV and
encoder-prior comparators. Report per-trial, regime and capture-age splits.

Decompose held-object error after prediction into four vectors: tool translation
forecast error, tool rotation error acting on the current true grasp offset,
change in the physical grasp displacement, and current grasp-estimation error
transported through the forecast rotation. Their vector sum must equal total
error. Object truth is used only for this evaluator-side decomposition, never
for fitting motion covariance. Grasp-estimation error includes sensing noise
and prior uncertainty; it does not separately identify each noise source.
Components are correlated: their squared magnitudes need not add to total MSE.

Success here means a transparent improvement in held-out uncertainty coverage,
with ellipsoid size reported to expose trivial inflation. Even approximately
95% pooled coverage does not establish conditional calibration or safe control.
Unmodeled rotation error, compliant grasp motion and degraded measurement noise
can still cause undercoverage. Retain these failures and diagnose them.

Archive this protocol, all runtime sources/configuration hashes, the split
manifest, fit/calibration motion records, and model before validation. Save raw
validation observations/plant arrays, per-origin predictions/decompositions and
compact summaries. Refuse output reuse.

```bash
OPENBLAS_NUM_THREADS=1 python -m perception_mpc.experiments.calibrate_motion_covariance
```
