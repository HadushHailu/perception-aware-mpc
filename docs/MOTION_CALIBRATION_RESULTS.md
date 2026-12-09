# Motion covariance calibration: improvement, but validation target not met

The fitted tool-motion model improves long-horizon object uncertainty coverage.
It does **not** achieve trustworthy 95% coverage on the faster validation motion.
Prediction means are identical to the fixed-floor comparator. MPC is unchanged.

The [predeclared protocol](MOTION_CALIBRATION_SPEC.md) used eight fit trajectories,
eight separate calibration trajectories, and eight fresh validation trajectories.
All seed sets are disjoint. Validation used two speeds absent from fitting and
calibration, on the same geometric path. Its eight trajectories were replayed
under five sensing conditions: 40 matched camera trials. Adjacent origins and
camera replays share plant trajectories; they are not independent samples.

## Held-out object coverage

These comparisons use the same fresh validation data for both methods. They
should not be compared directly with percentages from the earlier seed set.

| Condition | 100 ms: fixed / calibrated | 300 ms: fixed / calibrated | 600 ms: fixed / calibrated |
|---|---:|---:|---:|
| Nominal | 100.0% / 95.0% | 79.7% / 84.8% | 38.1% / 80.3% |
| 300 ms camera delay | 98.3% / 95.5% | 80.8% / 85.8% | 39.0% / 80.7% |
| 4x measurement noise | 99.7% / 79.8% | 75.6% / 80.8% | 38.4% / 79.5% |
| 1.2 s dropout | 100.0% / 95.0% | 79.7% / 85.2% | 38.1% / 80.3% |
| Delay + noise + dropout | 97.9% / 87.5% | 77.3% / 82.5% | 39.9% / 80.0% |

The calibrated covariance is narrower at 100 ms and broader at longer horizons.
For nominal observations its mean covariance trace changes from 30.18 to 8.06
mm² at 100 ms, 30.79 to 40.89 mm² at 300 ms, and 31.71 to 105.56 mm² at 600 ms.
Thus the update is not simply a uniform increase in uncertainty.

Narrower short-horizon covariance exposes the existing measurement-model
inconsistency during high noise. Current-position coverage is unchanged:
nominal 99.5%, noise 72.1%, combined 86.3%. A tool-motion model cannot repair
incorrect camera measurement covariance. Adding tool and grasp covariance also
approximates their dependence; it is not an exact joint error distribution.

All per-origin predicted positions and squared errors are identical between
fixed-floor and calibrated grasp predictors. Nominal object RMSE is 2.82, 7.03,
12.53 mm at 100/300/600 ms; combined-condition RMSE is 6.07, 8.96, 13.77 mm.
The experiment changes coverage, not tracking or mean accuracy.

## Why pooled coverage remains insufficient

The tool-only covariance model is fitted from encoder-derived residuals without
object truth or camera measurements. Its validation coverage is 84.2%, 82.0%,
78.4% at 100/300/600 ms. The corresponding calibration-split coverage is 98.5%,
96.0%, 97.5%. Calibration performance did not transfer to the faster motion.

| Tool-only validation motion | 100 ms coverage | 300 ms coverage | 600 ms coverage | 600 ms tool RMSE |
|---|---:|---:|---:|---:|
| Faster, time scale 0.75 | 63.5% | 57.4% | 47.4% | 15.95 mm |
| Slower, time scale 1.05 | 98.9% | 99.4% | 100.0% | 8.88 mm |

For nominal object predictions at 600 ms, individual fast-trial coverages are
50.9–53.4%, versus 100% on every slower trial. The horizon/displacement bins
therefore fail to capture enough motion dependence for this speed change.
We did not change the model, bins, floor, or calibration scales after inspecting
validation. Treat this as a failed validation target, not a calibrated controller.

## Separating the errors

Evaluator-side vector decomposition sums exactly to each realized object error.
The components are correlated; their squared magnitudes do not sum to total MSE.

| Component RMS at 600 ms | Nominal cameras | Combined sensing failures |
|---|---:|---:|
| Tool translation forecast error | 12.282 mm | 12.282 mm |
| Tool rotation acting on grasp offset | 0.075 mm | 0.075 mm |
| Change in physical grasp displacement | 0.265 mm | 0.265 mm |
| Current grasp-estimation error carried forward | 1.431 mm | 5.633 mm |
| Total object prediction error | 12.531 mm | 13.772 mm |

This identifies tool translation prediction as the dominant nominal long-horizon
error for this setup. Under combined sensing failures, grasp-estimation error
also matters. The decomposition uses object truth only for evaluation. Motion
covariance fitting uses encoder targets; deployment inputs are current robot FK,
the command schedule, and the frozen fitted model.

## Validation and artifacts

All 56 tests pass, including seven new checks for uncentered covariance fitting,
independent calibration, sparse-bin fallback, frame rotation, supported horizons,
object-truth exclusion, unchanged means, error decomposition, and split isolation.
No delivered observations were rejected by timestamp replay. Maximum compliant
weld deflection across all 24 plant trajectories was 4.01 mm; no trials were
discarded. This remains synthetic pose sensing and an ideal welded grasp.

Frozen evidence is in
[results/motion_covariance_calibration_v1](../results/motion_covariance_calibration_v1/README.md),
including the fitted and calibrated models, manifest/model hash, compact report,
fit/calibration/validation motion-error targets, and source snapshot. Full local
camera observations, plant arrays, per-origin predictions and vector components
are retained in `outputs/runs/motion_covariance_calibration_v1/`.

Next, develop a motion model conditioned on planned velocity/acceleration or a
servo-dynamics predictor. Treat these validation trials as development evidence
from this point forward and reserve a new untouched validation set. Also model
measurement-noise adaptation before interpreting combined-condition uncertainty
as calibrated. These are prerequisites to closed-loop MPC integration.
