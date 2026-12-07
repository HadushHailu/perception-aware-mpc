# Frozen pilot results

These files copy original summaries, manifests and available original source
snapshots. Their hashes and numeric outcomes are preserved. New runs go to ignored
outputs/runs/ and must not overwrite this evidence.

| Directory | Evidence |
|---|---|
| camera_failure_study | Original 39-episode noise/dropout comparison and exploratory tracking summaries |
| dropout_pause_v1 | Four paired comparisons against the earlier adaptive controller |
| joint_mpc_v1 | Six joint/frozen-model episodes and a same-belief diagnostic |
| camera_delay_v1 | Eight arrival/replay latency episodes |
| delay_covariance_v1 | Eight fresh/delayed-covariance latency episodes |
| uncertainty | Passive estimator benchmark report |

Historical manifest hashes refer to the original flat layout. Snapshots are kept
for inspection, not imported by current code or discovered as tests. Full raw logs
remain local under outputs/. See [reproduction](../docs/REPRODUCING.md) and
[findings](../docs/README.md).
