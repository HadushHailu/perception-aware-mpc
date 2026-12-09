# Calibration setup engineering receipt

Created 8 December 2026 with
`perception_mpc.experiments.prepare_covariance_setup`.
See the [setup specification and reproduction commands](../../docs/COVARIANCE_CALIBRATION_SETUP.md).

One stationary one-second physics check and three frozen-pose sensor-wiring
streams passed. Five targeted tests passed. These are engineering checks,
with **zero MPC calls and zero manipulation episodes**. Full-task completion,
estimator calibration and comparative performance remain unvalidated.

`report.json` records exact metrics and exclusions. `provenance.json` records
the original source/config/asset and local compiled-model/state hashes.
The public settings and observation files exclude evaluator fault schedules;
the explicitly named evaluator files contain them. The held state, overview
and three-view preview are preserved here. The large compiled model and metric
depth array remain in ignored `outputs/covariance_calibration_setup_v1/`.

The source/configuration hashes precede this explanatory documentation.
The study planning manifest remains unchanged and execution is not admitted.
