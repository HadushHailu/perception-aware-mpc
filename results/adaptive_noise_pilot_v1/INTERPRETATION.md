# Shared noise adaptation: validation and closed-loop results

The shared estimator now learns a camera measurement-noise variance multiplier
from synchronized wrist/overview disagreement. Both current filtering and the
shared future-camera model use it. All three common-model controllers were rerun
with identical adaptation settings. No hidden fault schedule or truth was used
by the estimator. See [method, assumptions and protocol](ADAPTIVE_NOISE_SPEC.md).

## Matched closed-loop Gaussian control

New grasp seeds 73011/73012 and sensor seeds 83011/83012 were absent from 905
scanned seed-bearing config/manifest/report/task/sensor files before first use.
The fixed-noise Gaussian control uses the same initial integration states,
scene, task, noise draws, faults, prediction model, solver settings and seed
pairs. Only the shared noise-learning option differs. All four paired interface
audits passed. Delivered values remain trajectory-dependent, as intended.

| Combined-fault case | Fixed-noise estimator | Adaptive-noise estimator |
| --- | ---: | ---: |
| Seed 73011: noisy-window position RMS error | 5.12 mm | 1.86 mm |
| Seed 73012: noisy-window position RMS error | 4.39 mm | 1.03 mm |
| Seed 73011: noisy-window mean 3D NEES | 13.50 | 1.20 |
| Seed 73012: noisy-window mean 3D NEES | 9.63 | 0.36 |
| Either seed: observed 95% ellipsoid coverage in noise window | 46.7% | 100% |
| Seed 73011: final XY placement error | 4.086 mm | 3.953 mm |
| Seed 73012: final XY placement error | 4.780 mm | 4.695 mm |

These windows use **arrival time** [4.3,7.3) s and only held-object estimates,
including dropout prediction intervals. Each seed contributes 30 correlated
time samples; 100% observed coverage is not an ensemble calibration guarantee.
The adaptive covariance is conservative on these realized trajectories. The
ideal consistent unbiased 3D ensemble mean NEES is 3; these two low averages do
not establish exact calibration.

The change clearly reduced noisy-window estimation error and overconfidence in
these paired cases. Final placement improved by only 0.08–0.13 mm and physical
success stayed 4/4 for both Gaussian variants. Do not turn the large intermediate
estimation-error improvement into a claim of equally large placement gains.

## Repeated three-controller comparison

| Adaptive controller | Physical / numerically reliable successes | Mean final XY error | Mean optimizer update |
| --- | ---: | ---: | ---: |
| Deterministic MPC | 4/4 | 2.930 mm | 15.29 ms |
| Frozen Gaussian CC-MPC | 4/4 | 4.099 mm | 19.78 ms |
| Joint belief-space MPC | 4/4 | 4.106 mm | 427.91 ms |

There were no forbidden contacts or rejected optimizations. Minimum sampled
clearance over the four cases was about 11.75–11.76 mm across modes. The shared
noise estimator did not create a practical joint-planning advantage in this
pilot: joint mode still used roughly 21.6x the average update time of frozen
Gaussian mode, with essentially the same outcomes. Deterministic MPC also
completed every task. This is a small setup-specific observation, not proof of
equivalence, a general ranking or a SOTA comparison.

All runs are OFFLINE, with physics paused during solves. The common 100 ms period
is a configured compute budget. These results are distinct from wall-paced
real-time admissions. The three-step/300 ms horizon, two synthetic camera pose
streams, 180 mm passage and hidden fault distributions are unchanged. The 300 ms
combined delay still prevents new future captures arriving inside the horizon;
no information-choice task or image-based perception is being claimed.

## Independent synthetic filter diagnostic

Across 300 independent, paired grasp random walks (120 steps of 100 ms each),
fixed and adaptive filters received the same two independent measurements, with
nominal isotropic 3 mm standard deviation, 4x standard deviation during [4,7) s,
and dropout during [5,6.2) s. Process diffusion matched the filter's declared
1 mm/sqrt(s). These are estimator trials, not 300 robot manipulation episodes.

| Noisy-window diagnostic | Fixed | Adaptive |
| --- | ---: | ---: |
| Mean 3D NEES | 20.16 | 3.53 |
| Empirical 95% ellipsoid coverage | 27.4% | 91.3% |
| Position RMS error | 4.21 mm | 2.53 mm |

This passed the prespecified engineering gate, but 91.3% remains below the nominal
95% coverage. Finite-sample scale uncertainty and adaptation lag are not fully
represented by this approximate Gaussian filter. There are 9,000 noisy-window
samples across trajectories, with within-trajectory correlation; no independent-
sample confidence interval or exact calibration certificate is claimed.

## Same-observation replay diagnostic

The previous fixed-noise recordings on retired seeds 73001/73002 were also
replayed through both estimators without generating new commands. Fixed-filter
NEES exactly reproduced the old logs (maximum discrepancy zero). Adaptive
noisy-window RMS errors decreased from 8.20/8.73 mm to 2.18/3.02 mm. These replay
results isolate filtering on identical observations; they are separate from the
new closed-loop outcomes above and are not additional manipulation trials.

![Matched noise diagnostics](../results/adaptive_noise_pilot_v1/noise_adaptation.png)

The first two panels show the first prelisted new combined-fault seed (73011),
with all paired cases retained in the tables and machine-readable comparison.
The third panel shows the independent synthetic diagnostic, not robot outcomes.

## Verification and provenance

- 150 regression tests passed, including delay replay, no duplicate adaptation,
  rotation/state-error invariance, dropout holds, and shared future-model parity.
- All 24 new recordings passed full-state and one-step physics replay audits:
  16 full manipulation trials plus eight short numerical gates.
- All four within-adaptive mode interface blocks and four fixed-versus-adaptive
  Gaussian paired blocks matched their declared common inputs/initial states.
- Detailed logs include learned variance scales and capture timestamps. Future
  camera precision uses the current delivered-data scale; no hidden future
  multiplier, dropout schedule or ground truth is credited.
- `results/adaptive_noise_pilot_v1` preserves 12 adaptive trials, calibration
  diagnostics, control-pair analysis and source/data hashes.
- `results/adaptive_noise_fixed_control_v1` preserves four fixed-noise control
  trials. Full raw MJB/state/clearance blobs remain indexed under ignored outputs.

A first Monte Carlo output attempt failed while serializing a NumPy boolean
into sample JSON. Its incomplete raw output remains under
`outputs/analysis/adaptive_noise_mc_v1`; corrected version 2 reran the same 300
seeds without changing adaptation parameters. Only version 2 is analyzed here.

One post-run metadata correction separates shared-model capability from actual
future-noise usage. The original adaptive run's generic
`future_joint_predictions_use_current_scale` flag was true for deterministic
mode too. Its actual graph zeroed predictive covariance/precision, and its
`comparison_mode`, future-camera and optimization flags identify that correctly.
The current logger corrects the generic flag. Original source snapshots and raw
logs are retained; physical behavior and reported metrics are unaffected.

## Limits and next step

The estimator identifies a **shared variance scale from two independent,
synchronized cameras**. It cannot identify shared bias, correlated errors,
individual camera noise changes or process-model mismatch; one camera alone
cannot update this statistic. It holds the latest scale when pairs are absent.
Nominal geometric covariance shapes are themselves approximations computed from
observations. This is a bounded covariance-matching heuristic, not a full
Bayesian noise posterior or proof of chance-constraint safety.

Next, validate correlated/bias faults and scale-estimation uncertainty, then use
more demanding geometry and an information-choice task with sufficient horizon
for delayed captures. Keep the same estimator in every comparator, and choose
new evaluation seeds after any further tuning.
