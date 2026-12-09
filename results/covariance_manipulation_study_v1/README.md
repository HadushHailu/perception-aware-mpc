# Fresh-seed covariance manipulation study v1: frozen, not run

This archive records preparation of the 240-episode application evaluation.
**No fresh robot episode or MPC call has started. There are no evaluation
results in this directory.** Earlier estimator and admission archives remain
unchanged.

- [Protocol](../../docs/COVARIANCE_MANIPULATION_STUDY_V1.md): matrix, endpoints,
  inference, stopping rules, media selection and sensitivity limits.
- [Preparation report](../../docs/COVARIANCE_MANIPULATION_STUDY_V1_PREPARATION.md):
  verification evidence and subsequent verify/run/analyze commands.
- `PREPARATION.json`: zero-execution receipt and 21 passing checks.
- `frozen.json` and `frozen.sha256`: immutable protocol, settings, seed audit,
  exact case order, retired-development variance bins and source hashes.
- `seed_pairs.json`: twenty explicit paired grasp/sensor seeds.
- `ledger.json`: all 240 cases, currently unattempted.
- `source_snapshot/`: all hashed source/configuration and protocol inputs,
  including the execution wrapper, analysis code and tests.
- `runtime_environment.json`: runtime versions observed at preparation.
- `artifact_sha256.json`: checksums for this preparation archive.

Seed history covers 321 matching JSON and compressed JSON files, including
ignored local output directories, with no overlaps in recorded seed-bearing
fields. Implicit ranges and unrecorded external runs are outside that audit.
No seed was selected by previewing its prospective grasp or noise trajectory.

The primary paper result remains the completed estimator-only study. The robot
application contrast is G-A minus G-F strict physical success in S2. Secondary
calibration and continuous outcomes preserve paired seed blocks and exposure
counts. All-success data retain binomial and paired uncertainty. The admitted
geometry and fault timing are preserved, including inactive passage constraints
and an outage that followed traversal in the admission case.

The local executable preparation remains under
`outputs/covariance_manipulation_study_v1/`. Subsequent execution must use that
frozen directory once. This results copy is a read-only preparation record;
it will not automatically update as the separate execution directory changes.
No new scene tuning, optimizer development, seed additions or scientific
failure replacements are permitted during the frozen evaluation.
