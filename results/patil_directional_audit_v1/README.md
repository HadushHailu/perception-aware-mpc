# Source and saved-direction audit v1

Ten saved slope-27 rows (35-39 in each camera case). Frozen value-only diagnostic:
290 production rollouts, 290 independent information-form rollouts and 144
covariance-only distance checks. Zero optimizer calls, new robot episodes,
commands, sensor acquisitions or controller/parameter changes.

The local model agrees at tiny displacements. Larger steps cross nearby
nearest-feature sets not represented in the samples and become cost-increasing,
while backtracking accepts tiny fractions without shrinking the next trust
radius. This identifies an observed mechanism in the reconstruction, without
claiming a globally sufficient repair or a limitation of the published method.

- `summary.json`: evaluation counts, runtime and replay errors.
- Camera JSONs: all saved-direction probes, independently computed forecast
  values and covariance sensitivities; no new optimized trajectory.
- `directional_findings.json`: derived feature crossings and consistency checks.
- `directional_model_audit.png`: model/actual merit and feature-set changes.
- `source_review.json`: primary references, review scope and artifact-access
  limits. No exact author code or independent nonlinear optimum was obtained.
- `freeze_receipt.json` and `sources/`: pre-evaluation input/source snapshot.
- `supplemental_receipt.json` and `supplemental_sources/`: explicitly post-audit
  derivation/plot code, report and updated admission registries.
- `verification_receipt.json`: source/budget/replay consistency and limitations.

The independent forecast shares the declared geometry; ray membership checks
are not an independent signed-distance proof. Scalar directional curvature is
inferred from the stored full prediction, not recovered as a full BFGS matrix.
Existing 67-test controller evidence is referenced without a test-suite rerun.
All previous failures remain preserved, and comparator admission remains false.
