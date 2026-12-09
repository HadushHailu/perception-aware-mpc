# Joint motion, future information and feedback for directional MPC

This opt-in extension is `belief-grasp-joint-directional`. The previously tested
`belief-grasp-directional` remains unchanged. Historical benchmark outcomes do
not apply to this larger optimization problem.

## Implemented mechanisms

1. Candidate joint motion changes camera geometry/speed, process scaling,
   object Jacobians and the resulting covariance inside the nonlinear solve.
2. Future camera acquisitions enter a fixed-lag estimation-error covariance
   window. Known delay is rounded up to prediction steps. A frame captured at
   node j can update the belief only at node j+delay. No pre-horizon in-flight
   frame is credited. No hidden future dropout or noise schedule is accessed.
3. Future feedback is optimized together with nominal commands. The first
   command is deterministic; future gains describe responses to future state
   estimates. Receding-horizon execution applies the first nominal action and
   replans, as in output-feedback MPC.

The nonlinear nominal state is seven joint angles and three local grasp-offset
components. Encoders are exact in this approximation. The Gaussian augmented
state contains physical deviations and a history of grasp estimation errors:
`z = [delta_q, delta_b, error_b_current, ..., error_b_capture_delay]`.
Its size is `10+3*(delay+1)`. A Joseph update corrects estimation errors and
cross-covariances, leaving physical covariance unchanged at the instant a frame
arrives. Subsequent feedback can change physical tracking uncertainty.

## Feedback policy and computation

The default optimizes a full 3x3 task-space matrix G at each future node:

`K_joint = -J_q^+ G J_object`,

where the damped Jacobian inverse and object Jacobian depend on candidate motion.
All nine G entries are free within the configured element bounds; the policy is
restricted to estimated object-position feedback. This does not optimize every
possible joint-space gain or establish closed-loop stability. With six nodes,
there are 42 mean commands and 45 gain parameters: 87 decision variables.

`feedback_parameterization=full_joint` instead exposes all 350 future 7x10
feedback entries (392 total variables). Initial limited-memory development
solves in this mode hit their CPU caps. It is not the validated default.
Regularization penalizes the derived joint-feedback matrices in either mode.
The default coefficient is 1e-4, selected in a retired captured-input diagnostic
after 1e-7 failed during full-task validation. This is development tuning;
validation seeds are not held-out evidence.
The bounded task-space policy is an explicit computational tradeoff.

The expected objective uses linearized position/orientation tracking covariance
and control covariance, plus common nominal tracking weights. The linearized
Gaussian output-feedback mechanism and augmented covariance reasoning build on
[Messerer et al. (2023)](https://arxiv.org/abs/2209.07973). Shared public robot,
cost definitions and LQR initialization are reused from the verified adapter;
this is not claimed as a new dual-control principle. The earlier joint-belief
controller had fixed feedback; this extension actually optimizes future gains.

## Constraints and limitations

Object/wall and object/table constraints use candidate-dependent Gaussian
normal-projection margins. The default uses box supporting planes selected from
the public warm-start geometry and held fixed during each solve. Every box lies
behind its supporting plane, so separation from that plane conservatively implies
separation from the box. Planes are refreshed at the next control update. This
avoids changing closest-box features inside the NLP; covariance, camera information
and feedback still vary with candidate motion. The earlier `sdf` option retains
changing closest-feature normals for numerical diagnostics.
Positive projection-variance floors stabilize square
roots and conservatively enlarge those margins. Future actuator projections
have a separate Gaussian risk allocation. State risk budget 0.05 and input risk
budget 0.05 are separate settings, not an overall 0.05 guarantee. Nominal joint,
hand-sphere and ceiling constraints are retained; full-arm stochastic collision
constraints are not provided.

The Markov process model maps the frozen empirical first-horizon tool-error
covariance to joints, with candidate speed scaling. It does not preserve the
baseline's full-horizon empirical correlations. Future camera information uses
smooth geometric availability and a public isotropic noise model. Availability
weights are uncalibrated; hidden bursts, noise multipliers and random future
losses are not predicted. Actual delayed measurements still use timestamp replay
and the common observation-pause wrapper. Synthetic pose inputs and a welded,
translation-only uncertain grasp remain experimental simplifications.

Nonconverged, nonfinite, covariance-indefinite or infeasible plans are rejected.
The selected hold policy and its covariance are logged separately from rejected
candidates. Three consecutive rejections terminate an engineering validation run
through the existing simulator termination interface. This is an evaluation
resource guard, not a certified safe physical stop. Physics pauses during solves;
computation overruns must be reported. New features do not inherit the original
controller's 100 ms runtime result or imply calibrated collision probabilities.

## Validation protocol

Use the shared optional runtime in `requirements-franka-benchmark.txt`.
`compare_joint_directional` freezes settings/source and first runs short nominal
and combined-fault numerical gates on retired 901/1001. Every gate must have at
least five accepted joint solves, finite residuals within tolerance, valid
covariance and no observed contacts. These short runs do not assess placement.
Only then run complete matched baseline/new-controller episodes for both sensing
conditions using the retired pair. This is engineering validation, not a held-out
SOTA or statistical superiority study. Fresh paired performance comparisons
require a separately frozen study after numerical validation.

Tests check motion/gain derivatives, information dependence, no mutation of the
current filter, delivery causality, physical/estimation covariance separation,
positive semidefiniteness and agreement with independent NumPy and Monte Carlo
recursions. Full-task evidence and runtime must be reported separately.
