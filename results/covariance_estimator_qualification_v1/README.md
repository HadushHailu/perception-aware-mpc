# Four-estimator engineering qualification

The independently written VB-AKF equations, common interface and development
fit pass the bounded protocol; 19 targeted tests pass. Twelve development
streams, 64 nominal streams and two fault streams are development-only:
264 filter evaluations, zero robot episodes, MPC calls or parameter searches.

See [implementation and interpretation](../../docs/COVARIANCE_ESTIMATOR_QUALIFICATION.md).
`manifest.json` records settings and source hashes; `fixed_development_fit.json`
records the label-free fit. `report.json` contains coverage, independent-sample
intervals, numerical checks and timing. `nominal_final_samples.json` and
`fault_samples.json.gz` preserve scores. The hand-derived equation fixture is
`tests/fixtures/vb_2009_scalar_update.json`.

These results do not reproduce the original benchmark, establish calibrated
posteriors or measure closed-loop manipulation. Later Franka camera replay is
a separate receipt. No source/configuration used here was changed to improve
the qualification outcomes.
