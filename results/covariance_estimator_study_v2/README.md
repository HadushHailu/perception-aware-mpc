# Frozen estimator-only covariance study, version 2

Completed one predeclared evaluation: 300 independent seed blocks, 900 streams,
3,600 filter evaluations, 432,000 posterior updates, zero robot episodes and
MPC calls. All cases and the independent audit pass integrity checks. No
parameter search or additional evaluation batch was performed.

See [results and interpretation](../../docs/COVARIANCE_ESTIMATOR_STUDY_V2_RESULTS.md)
and the unchanged [protocol](../../docs/COVARIANCE_ESTIMATOR_STUDY_V2.md).

- `frozen.json` and `frozen.sha256`: configuration, development-bin edges,
  disjoint evaluation seeds, development references and source hashes.
- `source_snapshot/`: the source/configuration and development receipts at freeze.
- `raw/` and `raw_sha256.json`: all 300 compressed seed blocks and checksums,
  including truth, public measurements, observation masks, posterior means/full
  covariances, noise parameters, NIS and update timing.
- `ledger.json`: all seed blocks and completed conditions.
- `STATUS.json`: preserved collection-stage receipt, before analysis.
- `analysis.json`, `curves.json`, `reliability.json`: complete fixed analysis.
- `independent_audit.json`: raw-input, outage propagation and primary-contrast audit.
- `runtime_environment.json`: numerical runtime versions; plotting was separate.
- `figures/`: inspected scientific PNG/SVG figures and rendering metadata.
- `COMPLETION.json`: authoritative final completion/analysis/audit receipt.

Recompute the saved analysis without generating new observations, from the
repository root and with matching frozen sources:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.analysis.analyze_covariance_study \
  results/covariance_estimator_study_v2
```

The existing collection receipt permits analysis recomputation. To regenerate
figures, copy `analysis.json`, `curves.json` and `reliability.json` into a new
directory and pass that directory to `plot_covariance_study` in an environment
with Matplotlib. The plotter refuses to overwrite existing figures.
Do not launch another evaluation with these seeds. These are synthetic
estimator results, with no manipulation or universal algorithm-ranking claim.
