# Joint directional controller: implementation and engineering validation

The opt-in `belief-grasp-joint-directional` implements the three previously
missing mechanisms: candidate motion changes uncertainty inside the solve,
future camera updates arrive at their known delayed times, and future feedback
matrices are optimized jointly with nominal motion. It is an experimental alternative to
the tested `belief-grasp-directional` baseline.

The default optimizes every entry of future 3x3 task-space feedback matrices
(87 decisions with six horizon nodes). A full 7x10 joint-feedback option exists,
but its early numerical smoke solves hit their CPU caps. These policy classes
must be distinguished when describing the implementation.

## Evidence

Nine new mechanism tests check motion and gain derivatives, delayed delivery,
physical versus estimation covariance, independent NumPy/Joseph recursion,
Monte Carlo propagation, and conservative box supporting planes. The full
optional-runtime suite passed 126 tests. No current filter state is mutated
by hypothetical future observations.

Three retired-seed, 0.5 s development runs are preserved in
`results/joint_directional_numerical_development`: full gains plus limited-memory
Hessians accepted 0/5 solves; task-space gains plus limited-memory Hessians also
accepted 0/5; exact Hessians accepted 5/5. These are numerical smoke checks,
not placement experiments. Exact Hessians and split compilation are used in
subsequent validation.

Validation uses the retired grasp/sensor pair 901/1001, the 180 mm passage,
and matched nominal/combined sensing conditions. Combined sensing introduces
300 ms camera delay, increased noise and camera dropout through the common
simulator. Both methods receive the same current-estimator, pause, release and
plant interfaces. Future fault schedules are hidden from the planner. New
future-information and process models differ from the baseline's frozen
full-horizon covariance heuristic; this is not an isolated three-factor ablation.
The camera inputs are synthetic pose detections. Neither the sensor generator
nor the future-information model performs RGB-D image inference or occlusion
testing.

Version 1 passed both short startup gates, then terminated both new-controller
full episodes after three consecutive rejected CPU-capped solves near passage
entry. The baseline completed both episodes. Version 2 replaces changing
closest-feature normals with public supporting planes held fixed per solve;
full candidate covariance, future information and optimized gains remain in
the NLP. Both full episodes again failed before reaching the scheduled noise/dropout
windows. Supporting planes did not resolve the failure, so changing obstacle
normals is not established as its cause. These versions do not demonstrate
robustness to the scheduled increased noise or dropout.

## Regularized version 3

Increasing the derived-feedback regularization from 1e-7 to 1e-4 produced an
accepted converged captured-input replay. The initial replay harness omitted
covariance initialization and is preserved as a harness error; the corrected
replay reconstructed the warm start and passed. This is development tuning,
not independent evidence. Version 3 then reran both startup gates and all four
full episodes. These results reuse the same retired pair; repeated versions
are not independent trials.

| Sensing | Controller | Strict success | XY error (mm) | Rejections | Mean optimizer (ms) | Full update overruns |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| nominal | directional baseline | True | 5.145 | 0 | 34.10 | 0/140 |
| nominal | joint directional | True | 5.071 | 0 | 917.00 | 90/140 |
| combined | joint directional | True | 6.171 | 0 | 3113.28 | 90/159 |
| combined | directional baseline | True | 6.271 | 0 | 32.18 | 0/159 |

Active joint solves (excluding post-release continuation and observation holds)
averaged 1.409 s in nominal, 4.826 s in combined.
Both full sensing windows were reached in version 3. The combined protocol
used 300 ms delay, a 4x noise standard-deviation multiplier over 4–7 s, and
missing camera captures over 5–6.2 s. Actual delivered ages and observation
holds are summarized in `execution_audit.json`.

The frozen-source audit independently recomputed smooth public-camera
information and visibility using NumPy and MuJoCo FK, then replayed augmented
covariance, object projection, optimized task-space gains, and state/input
margins. Maximum covariance discrepancy was 5.42e-20;
all audited selected plans met the configured numerical feasibility tolerance.
These checks establish implementation consistency, not calibrated physical
collision probabilities.

## Interpretation

Implementing belief-space mechanisms does not establish improved manipulation.
Short numerical gates did not predict full-task solver reliability. Nonconverged
plans are rejected, and the simulator ends a validation episode after three
consecutive rejections; this resource guard is not a certified physical stop.

Physics pauses while solving. Runtime is measured and exceeds the 100 ms
control budget for the joint optimization. The earlier baseline/reference
runtime comparison does not transfer to this controller. No general safety,
real-time, novelty or SOTA-superiority claim follows from these diagnostics.

The regularized version now completes the full retired-seed tasks, but the
small placement differences do not establish superiority. The next targets are
computation cost, covariance calibration and sensitivity to regularization,
followed by separately frozen fresh-seed comparisons and matched mechanism
ablations. Runtime prevents treating these paused-physics successes as real-time
execution successes.

See [model and limitations](JOINT_DIRECTIONAL_SPEC.md) and
[reproduction](REPRODUCING.md). The Gaussian output-feedback formulation builds
on Messerer et al.; optimizing feedback and information is not claimed as an
original dual-control principle.

Archives: `results/joint_directional_numerical_development`,
`results/joint_directional_validation_v1`, `results/joint_directional_validation_v2`,
and `results/joint_directional_validation_v3`. Every version keeps its own
source/configuration snapshot, raw policy records and interpretation. Earlier
negative versions must not be pooled with the final pilot as independent trials.
