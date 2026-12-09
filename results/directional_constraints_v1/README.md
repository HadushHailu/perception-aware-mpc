# Frozen directional-versus-spectral comparison

Eighteen episodes: three paired grasp/sensor seeds, three camera conditions,
two projection rules. Both methods achieved 9/9 strict precision placements,
with no recorded collisions or optimizer rejections. Directional covariance
margins averaged 17.5% smaller; mean placement differed by only 0.0097 mm and
mean computation increased about 16.2%. No practical task advantage is shown.

See [findings](../../docs/DIRECTIONAL_CONSTRAINTS_RESULTS.md) and the exact
archived [protocol](source_snapshot/docs/DIRECTIONAL_CONSTRAINTS_SPEC.md).

- `report.json`, `runs.csv`, `summary.csv`: all outcomes, margin statistics,
  path lengths, solver/runtime metrics and original raw result paths.
- `pairs.csv`: every paired difference, including both success/collision outcomes.
- `episodes/`: exact result files for all 18 trials, with paths mirroring the raw study.
- `manifest.json`: study settings, frozen covariance model hash, source hashes.
- `motion_covariance_model.json`: unchanged empirical model used by both methods.
- `source_snapshot/`: runtime sources, configurations, declared tests, protocol and model input.

Full per-node margins/covariances, trajectories, optimizer and sensor-delivery
logs remain local under `outputs/runs/directional_constraints_v1/`. All projected
margins were checked against their spectral envelope. Initial mean/covariance
forecasts and hidden offsets were checked for equality within each method pair.

Reproduce from the repository root with a fresh output directory:

```bash
OPENBLAS_NUM_THREADS=1 python -m perception_mpc.experiments.compare_directional_constraints \
  --output outputs/runs/directional_constraints_v1_rerun
```

Partial studies may use `--resume` only with matching manifests and sources.
Future source changes require a new study directory; preserve this evidence.
The nominal risk parameter does not establish calibrated collision probabilities.
