# Retired-seed safety setup validation: not admitted

Exactly two nominal attempts were made, one in each retained version. Both
terminate before passage/placement. No adaptive, sensing-fault, margin-only
intervention or fresh evaluation episode was started. The completed 240-case
study remains unchanged.

Read the [results and gate accounting](../../docs/COVARIANCE_SAFETY_SETUP_RESULTS.md),
[V1 protocol](../../docs/COVARIANCE_SAFETY_SETUP_V1.md) and
[V2 continuation](../../docs/COVARIANCE_SAFETY_SETUP_V2.md).

- `v1/`, `v2/`: original freezes, source snapshots, stopped ledgers, reports and
  case evidence. JSON controller/camera logs are losslessly compressed; original
  uncompressed hashes remain in the recording metadata.
- `audit.json`: source, recording and prior-archive integrity; both per-case
  physics replay receipts pass, covering 3,550 transitions and 73 posteriors.
- `figures/`: partial-clearance, planned-constraint and rejection diagnostics.
- `media/nominal_stop/`: V2 partial-run replay; this is a failed nominal task.
- `postprocessing/`: saved-data plotting and final-verification code.
- `VALIDATION_STATUS.json`: explicit failed/unattempted gate accounting.
- `artifact_sha256.json`: checksums of every other archived file.

The large `recording/model.mjb` binaries are omitted from this compact archive.
Their hashes and complete local paths are retained in `audit.json`. Full raw
recordings are under `outputs/covariance_safety_setup_v1/` and
`outputs/covariance_safety_setup_v2/`; use those directories for native replay.
The archived state arrays and compressed update logs alone do not suffice for
full physics replay without the exact recorded model. All original sources,
configs, tests and saved regression candidates are snapshotted.

Positive mesh clearance applies only to the recorded partial trajectories.
Full nominal safety, actual fault overlap and covariance-driven motion are
unvalidated. Eight guard/regression checks pass; the opt-in gripper certificate
adapter is not admitted as a full-task controller. No automatic further repair,
seed addition or larger comparison is authorized by these results.
