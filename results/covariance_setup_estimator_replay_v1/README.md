# Saved Franka camera-stream estimator replay

Four estimators process three frozen-pose setup streams: twelve replays and
1,440 updates, with zero new sensor streams, robot episodes or MPC calls. Public
encoder transforms and camera measurements enter estimators; object truth is
evaluator-only. All estimates remain finite and covariances positive definite.
The twelve missing S2 captures and observation recovery are preserved.

See [implementation and NIS timing limits](../../docs/COVARIANCE_ESTIMATOR_QUALIFICATION.md).
`report.json` records input/source hashes and interface summaries;
`samples.json.gz` preserves posteriors and separately labeled evaluator scores.
Single stationary-stream errors are not comparative performance or calibration
evidence.
