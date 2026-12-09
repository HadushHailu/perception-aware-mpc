# Frozen motion-covariance diagnostic

Eight fit, eight calibration, and eight validation plant trajectories. Validation
uses 40 matched camera replays. Long-horizon coverage improves, but the model
fails the 95% coverage target on faster motion. MPC remains unchanged.

See [findings](../../docs/MOTION_CALIBRATION_RESULTS.md) and the archived
[protocol](source_snapshot/docs/MOTION_CALIBRATION_SPEC.md).

- `manifest.json`: split settings, runtime source hashes and frozen model hash.
- `fitted_model.json`: second-moment shapes fitted from the first split.
- `calibrated_model.json`: empirical scales from the second split, frozen before validation.
- `*_motion_errors.csv`: encoder-derived tool-error targets for all three splits.
- `report.json`: tool coverage, object prediction/coverage/size summaries,
  per-trial/regime/age splits, evaluator-side error decomposition, plant and replay diagnostics.
- `source_snapshot/`: exact hashed runtime sources, configs, protocol and declared test file.

Full plant arrays, synthetic camera observations, per-origin predictions and
error components remain local under `outputs/runs/motion_covariance_calibration_v1/`.
They are not required to inspect or reproduce fitting/calibration from the
included tool-error targets. Raw trajectories are required for complete evaluation.

Reproduce the study from the repository root, using a fresh destination:

```bash
OPENBLAS_NUM_THREADS=1 python -m perception_mpc.experiments.calibrate_motion_covariance \
  --output outputs/runs/motion_covariance_calibration_v1_rerun
```

Current sources may later change. The snapshot preserves the original experiment
inputs; do not overwrite these frozen files with a changed-source rerun.
