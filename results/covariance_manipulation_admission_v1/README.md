# Covariance manipulation admission v1

All twelve prelisted retired-seed tasks pass, with 1,680 optimizer calls and
zero rejections. This is one seed pair, 901/1001, repeated across four pipelines
and three sensing conditions. It is an engineering gate, not twelve independent
trials. No fresh evaluation was launched, estimator tuned, or solver changed.

The [results discussion](../../docs/COVARIANCE_MANIPULATION_ADMISSION_RESULTS.md)
explains improved estimation without improved placement/completion. All cases
finish with positive sampled forbidden clearance. Obstacle constraints remain
inactive and the scheduled outage begins after passage exit.

- `COMPLETION.json` records final admission completion and scope.
- `frozen.json` and `frozen.sha256` preserve pre-execution settings and checks.
- `source_snapshot/` preserves the exact hashed controller/configuration sources.
- `ledger.json`, `report.json`, and `independent_audit.json` account for all cases.
- `S0/`, `S1/`, and `S2/` retain case outcomes, P/error updates, raw controller
  and observation logs, covariance predictions, margins/slacks, holds, timing,
  geometry summaries and recording checksums. Large JSON logs use gzip.
- `figures/` contains scientific PNG/SVG plots and plotting provenance.
- `media/S2_G-A/` contains the recorded three-view replay and four sets of stills.
  This is the prelisted G-A admission case, not a selected winning evaluation
  trial. The four-panel evaluation video is not produced by this admission.
- `post_execution_analysis_source/` preserves the independently hashed audit
  and figure code added after execution; neither changes experiment outcomes.
- `full_raw_sha256.json` inventories the complete local output, including files
  omitted here. `artifact_sha256.json` checks this curated archive.

Complete compiled models, integration states and per-body signed-distance
traces stay local under `outputs/covariance_manipulation_admission_v1/`.
This archive omits those large binaries/traces and intermediate figure drafts.
They are needed to independently repeat the full physics/geometry audit; hashes
and audit receipts alone are not a substitute for the omitted raw states.
`calibration_updates.json.gz` contains evaluator truth, posterior means and full
3-by-3 world covariances for every command update, including observation holds.
Truth-bearing files are evaluation outputs, not controller inputs.

Audit the saved full local run without new controller or physics episodes:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.analysis.audit_covariance_admission \
  outputs/covariance_manipulation_admission_v1
```

The one-shot experiment runner refuses a second execution in its original
output directory. Tests and preflight replays do not launch robot tasks.
The earlier estimator archive remains unchanged and is not pooled with this
retired-seed admission. Sampled geometry and paused-physics timings do not
establish continuous-time safety or real-time scheduling performance.
