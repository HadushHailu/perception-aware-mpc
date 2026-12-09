# Sampled-branch closed-loop revalidation v2

Two predeclared initial plans failed at slope 27 on QP fallback status. Neither
case applied a command or acquired a sensor frame. No tuning or retries.

- `summary.json`: attempted cases and task failure scores.
- `analysis_summary.json`: frozen-source and trace checks; zero accepted plans.
- `failure_analysis.json`: independent rejected-candidate forecasts and six
  converged-stage certificates. Failed QP residuals are logged, not independently
  verified; full QP matrices and polished vectors were not captured.
- `freeze_receipt.json` and `sources/`: original snapshots before the first case.
- `targeted_tests.json/log`: 58 passing tests before the run.
- `supplemental_receipt.json` and `supplemental_sources/`: explicitly post-run
  analysis source, additional fixture and written report.
- `verification_receipt.json`: test/execution snapshot consistency and coverage.
- PNGs and MP4: step-zero failure records, without executed motion. The MP4 is
  one second, eight static frames; see `media_metadata.json`.
- Case subdirectories: complete raw prior/candidate/stage logs and episode data.

This is failed engineering revalidation, not published comparator admission,
a successful closed-loop behavior test or performance evidence. Earlier archives
are preserved. The next bounded diagnostic must capture and independently check
complete failed QPs before changing fallback acceptance.
