# Matched Franka output-feedback comparison: version 2

Eight finished episodes, two paired grasp seeds, nominal and combined faults.
Our directional MPC and the regularized published OF-SMPC adaptation each
completed 4/4 tasks with strict success and zero recorded collisions. Mean logged
optimizer time was 37.94 ms versus 1,082.25 ms. This is an exploratory transfer
pilot, not proof of general SOTA superiority.

Read [the interpretation](../../docs/FRANKA_LITERATURE_RESULTS.md) and the
[frozen protocol](source_snapshot/docs/FRANKA_LITERATURE_SPEC.md) before using
these numbers. The reference has different risk/process assumptions and a
conservative variance regularization. Physics pauses for solves.

- `report.json`, CSVs and `STATUS.json`: all case outcomes and coverage.
- `manifest.json`, `source_snapshot/`: frozen settings, runtime and source hashes.
- `nominal/`, `combined/`: complete raw per-episode logs and waypoints.
- `integration_precheck/`: the full retired-seed admission task.
- `audit.json`, `reference_steps.csv`: independent report/covariance replay audit.
- `analysis_scripts/`: exact audit and figure-generation scripts.
- `validation_tests.log`: all 117 tests passed.
- `SHA256.json`: checksums of all archived files except the checksum file itself.

![Comparison](figures/comparison.png)
