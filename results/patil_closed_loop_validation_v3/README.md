# Post-QP-repair closed-loop validation v3

Exactly two frozen cases attempted once. Both initial plans pass their former
QP rejection points, then exhaust 40 SQP iterations at visibility slope 27.
Zero commands, sensor frames or completed episodes. No tuning or retries.

- `summary.json`: failed task scores and execution timing.
- `analysis_summary.json`: source/trace audits; zero accepted plans.
- `stop_analysis.json`: independent rejected-candidate forecasts, six valid
  earlier stage certificates, and independently confirmed failed final stopping
  checks. Tiny accepted SQP increments do not establish stationarity.
- `former_qp_admission_checks.json`: exact saved-control comparison and evidence
  that the formerly rejected fallback QPs and subsequent nonlinear trials pass.
  Full QP matrices are not recaptured here; earlier verified captures are kept.
- `freeze_receipt.json` and `sources/`: snapshots before the first case. The
  protocol's prepared-status field is an immutable pre-execution description;
  this summary and receipt record the subsequent run.
- `preflight.json` and `referenced_targeted_tests.json/log`: reused 67-test
  evidence for unchanged sources. No test-suite rerun is claimed for this run.
- `supplemental_receipt.json` and `supplemental_sources/`: post-run inspector,
  report and updated admission registries, separately labelled.
- PNGs/MP4: initial-state failure records. The video is one second, eight static
  frames; no motion, observations or empirical uncertainty reduction occurred.
- Camera directories: complete priors, candidate/stage traces and episode data.

This is failed closed-loop engineering validation. The QP admission repair is
active, but full SQP/homotopy and closed-loop reaching remain unvalidated. All
prior failures are preserved. Next: inspect saved visibility models and merit
backtracking before another episode or numerical correction.
