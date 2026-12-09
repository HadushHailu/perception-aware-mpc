# Fresh-seed nominal readiness results

**All 18 nominal episodes passed.** Three new paired seeds were tested on passage, precision and stacking, with fixed and adaptive covariance. No episode was retried or replaced. These seeds are excluded from independent evaluation.

| Task | Method | Successes | XY errors by seed (mm) | Minimum forbidden clearance (mm) |
|---|---|---:|---|---:|
| passage | G-F | 3/3 | 4.007, 5.032, 3.059 | 11.787 |
| passage | G-A | 3/3 | 3.987, 4.928, 3.201 | 11.792 |
| precision | G-F | 3/3 | 3.659, 4.695, 2.739 | 11.790 |
| precision | G-A | 3/3 | 3.644, 4.585, 2.874 | 11.780 |
| stack | G-F | 3/3 | 3.872, 5.161, 2.561 | 11.833 |
| stack | G-A | 3/3 | 3.851, 5.055, 2.659 | 11.845 |

All 126,000 one-step physics replay transitions passed. Every case had zero rejected optimizer updates and positive independent forbidden clearance. Every stacking case passed all 500 final-second support-stability samples.

The engineering admission gate passed. Three independent seeds do not establish a high nominal success rate or prove robustness. The purpose was to detect obvious setup dependence before freezing the independent comparison.

## Frozen independent-study design

Design: `docs/COVARIANCE_MULTITASK_EVALUATION_V1.md`, with ordered cases in `configs/covariance_multitask_evaluation_v1.json`. Thirty independent paired seeds, 480 episodes: passage nominal/noise-only/outage-only/combined; precision and stacking nominal/combined; both methods throughout. The sample-size rationale targets calibration-estimation precision, not statistical power for small success-rate changes. All development outcomes remain separate.

The new scoring code exactly reproduced archived coverage error and NEES on a retained passage case. Thirteen launch, archive, factor-matrix, scoring and exposure tests passed. The lossless archival implementation verified all 34 files of a representative real episode byte-for-byte. The main runner preserves scientific failures and stops on execution/integrity faults; it prevents repeat execution and archives every file before removing only the newly created uncompressed episode directory.

## Launch status

**Independent evaluation has not started.** Storage admission requires 27.285 GB free on the archive filesystem, including 480 archives budgeted at 40 MB each, working space and an 8 GB reserve. A representative archive measured 32.814 MB. Request 30 GB free to allow a small additional cushion. Current space is insufficient. No existing results were deleted, no independent seeds were consumed, and no main-study execution directory was created.

Once suitable storage is provided, prepare the independent execution freeze and run the declared case list. The new runner is `perception_mpc/experiments/run_covariance_multitask_evaluation.py`, with `prepare --archive-directory PATH` and `run` modes. A different archive filesystem is allowed; local working space must retain its own reserve. No further nominal screening is planned for this unchanged design.
