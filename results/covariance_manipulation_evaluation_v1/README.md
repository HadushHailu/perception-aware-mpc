# Fresh-seed covariance manipulation evaluation v1

Completed: 240 prelisted episodes, twenty paired seed blocks, four pipelines and
three conditions. All scientific outcomes were retained; no cases were replaced,
seeds added or frozen controller settings changed. The original preparation
archive at `../covariance_manipulation_study_v1/` remains unchanged.

See the [results and interpretation](../../docs/COVARIANCE_MANIPULATION_EVALUATION_RESULTS.md)
and [unchanged protocol](../../docs/COVARIANCE_MANIPULATION_STUDY_V1.md).
The paper's primary calibration evidence remains the separate completed
300-seed estimator study; robot evidence is an application evaluation.

The S2 application-primary G-A minus G-F strict-success difference is
0.0 percentage points. Read `analysis.json` for its
paired interval and matched counts; observed equality cannot establish
equivalence or a small collision probability. There are
216/240 strict successes and
0 optimizer rejections.

## Contents

- `frozen.json`, `frozen.sha256`, `seed_pairs.json`, `source_snapshot/`: exact
  pre-execution inputs, methods, ordering, seeds, bins and source hashes.
- `ledger.json`: all 240 completed cases and their original endpoint hashes.
- `STATUS.json`: the original collection-stage receipt; it correctly records
  collection finished with analysis pending at that stage.
- `COMPLETION.json`: final analysis, audit and curation receipt.
- `FINAL_VERIFICATION.json`: exact statistical reanalysis, lossless-log checks,
  media inspection/decoding, frozen-input and original-preparation integrity.
- `analysis.json`: frozen paired inference, window denominators, reliability
  bins, physical endpoints, timing, activity and descriptive contrasts.
- `reporting_extract.json`: compact results tables and post-hoc failure timing;
  the original frozen inference is retained in `analysis.json`.
- `episodes/`: original case summaries, all posterior updates, result and
  recording metadata, signed-geometry summaries and compressed supporting logs.
- `independent_audit.json`, `raw_case_sha256.json`: independent endpoint,
  posterior, propagation, physics-receipt and input-integrity checks.
- `posterior_blocks.npz`: compact arrays with explicit valid/held masks;
  invalid array entries are zero-filled and must be masked.
- `curves.json`, `figures/`: reproducible scientific figures and numerical curves.
- `media/`: preselected first S2 seed pair in four panels and the earliest
  failed case in frozen order. Videos replay recorded states after collection.
- `postprocessing/`: saved-data audit, plotting, media and archive scripts.
  They were developed outside the frozen production tree and never used by
  the controller. Their hashes are recorded separately.
- `report.json.gz`, `execution.log.gz`: full collection report and run log.
- `compressed_log_sha256.json`: hashes before/after lossless supporting-log
  compression; `.json.gz` contents preserve their original JSON bytes.
- `artifact_sha256.json`: checksums of every other archived file.

## Reanalysis and raw-data limits

From the repository root, the original frozen statistical analysis can be
recomputed from this archive without starting a robot episode:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.analysis.analyze_covariance_manipulation \
  results/covariance_manipulation_evaluation_v1
```

This verifies frozen repository inputs and original summary/posterior hashes.
Use a disposable copy if preserving every archive byte is required.

Large MuJoCo model binaries, full physics-state arrays, control-boundary logs
and dense per-body distance traces remain in the ignored local execution
directory `outputs/covariance_manipulation_study_v1/episodes/`. Their hashes are
retained, but these raw files are **not included in this compact archive**.
Full physics replay, rerendering and repeating the raw-data audit require
those local raw files and the recorded runtime. The archived receipts document
checks actually performed; checksums alone do not substitute for raw data.

Rendered cameras are illustrative; controller measurements are synthetic poses.
Physics pauses during optimization. Neither the videos nor measured optimizer
times establish real-time execution, image-perception robustness or collision
risk calibration. Sampled forbidden geometry and legacy tolerated-contact
criteria are reported separately. No camera delay is tested here.
