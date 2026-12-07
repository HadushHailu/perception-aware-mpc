# Joint motion and future uncertainty optimization

`belief-joint` optimizes joint-velocity commands through a nonlinear motion and
covariance rollout. Future uncertainty is recomputed for **every candidate inside
the optimizer**, and its sensitivities enter the objective and constraint Jacobian.
It is no longer frozen at the previous plan during the solve.

This is joint motion/covariance optimization within the project's existing
kinematic and Gaussian position-feedback approximation. It is not a full nonlinear
robot/vision belief-state model, a POMDP solution, or a reproduction of PAS-MPC.

## Single-shooting formulation

Decisions are the seven joint velocities at each of six prediction intervals.
Joint positions obey `q[k+1] = q[k] + dt*u[k]`. Nonlinear robot forward kinematics
produce predicted object/hand centers and camera poses. The estimated grasp-center
offset is fixed in world coordinates within the horizon, as in the earlier pilot.

Candidate camera geometry determines a translation measurement-variance shape
from distance, image-edge geometry, and camera speed. Learned measurement scales
are taken from the current filter and held fixed over this horizon; future unknown
regime changes and future observations are not supplied. A smooth field-of-view
gate weights the measurement information. This is a differentiable information
approximation, not a calibrated probability of visibility or image occlusion model.
Independent views add their information. Orientation uncertainty is not included
in this future covariance objective; the current estimator still tracks orientation.

Candidate object-center speed also changes the assumed process variance:

`Q[k] = q_base * (1 + process_speed_weight * ||v_object[k]||²) * I`.

This is an explicit model assumption, not a learned force-to-state covariance law.

## Coupled covariance dynamics

The augmented error is `[tracking error; estimation error]`, with tracking block
`T`, estimation block `E`, and cross block `C`. For position integrator feedback,
`a = 1-dt*feedback_gain` and `b = dt*feedback_gain`. If `information` is the fused
scalar camera information and `P = E+Q`, the Kalman correction is

`D = I-L = inverse(I + information*P)`.

The rollout applies:

```
T_next = a²*T + a*b*(C+Cᵀ) + b²*E + Q
C_next = (a*C + b*E + Q)*Dᵀ
E_next = D*(E+Q)
```

This retains shared process noise and tracking/estimation cross covariance. The
first future measurement affects estimation immediately and tracking through
subsequent feedback, not retroactively in the same interval. Tests check this
delay and agreement with the previous augmented-matrix recursion.

Initial tracking and estimation share the current conditional belief error, with
an additional configured servo variance in the tracking block. The feedback gain
remains a surrogate, not the exact closed-loop sensitivity of the NMPC solver and
MuJoCo position servos. That approximation still requires physical validation.

## Objective and constraints

The existing tracking, orientation, posture, and velocity-reference objective is
augmented with weighted sums of `trace(T[k])` and `trace(E[k])`. Both depend on the
candidate controls. Covariance entries are derived by the recursion, not freely
optimized; the solver cannot independently choose artificially small covariance.

Object clearance uses a smooth spectral upper bound:

`margin[k] = Gaussian_quantile * sqrt(tau*logsumexp(eigenvalues(T[k])/tau))`.

The log-sum-exp approximates the largest covariance eigenvalue from above and is
differentiable at repeated eigenvalues. It replaces the nondifferentiable maximum
eigenvalue. Its derivative and all future measurement/process sensitivities enter
the object/obstacle and table-clearance Jacobians. Robot joint limits and velocity
bounds are unchanged. Partial robot collision proxies and node-wise Gaussian
tightening remain approximations, not a proven physical risk bound.

After object release, perception cost and object uncertainty tightening are
disabled for tool retreat. Subsequent logged candidate covariance describes the
nominal tool-point surrogate; it is not a prediction of the detached object.

## Analytical derivatives

MuJoCo spatial Jacobians differentiate object/camera positions and camera rotations.
Forward matrix sensitivities propagate through camera information, speed-dependent
Q, matrix inverse/Kalman gains, cross covariance, perception cost, and spectral
margin. No frozen covariance derivative or finite-difference optimizer gradient is
substituted. The depth clamp/noise-shape cap is piecewise differentiable; derivative
checks avoid the exact clamp kink and explicitly test the smooth field-of-view edge.

## Baseline and pause behavior

`belief-joint-frozen` uses the **same** sensor/filter, covariance model, smooth
visibility, cost weights, and pause wrapper. It freezes the covariance rollout at
the warm-start plan within each solve, so the perception term is constant during
that solve and the constraint margins have no action derivative. This isolates
the new coupling instead of conflating it with a different estimator or model.

Both modes retain the observation-loss pause and three-frame reacquisition rule.
Unexpected camera dropout is handled when observed; its hidden schedule is never
used in prediction. Actual measurements remain synthetic pose observations.

`belief.json` records the covariance actually used in the optimization separately
from covariance recomputed along its selected plan. Coupled mode uses the same
rollout for both; frozen mode may differ. Prediction logs also include camera
information and smooth visibility weights. These are model outputs, not truth.

## Run

```bash
# Interactive joint controller, common 10 Hz task:
./launch_controller.sh --controller belief-joint --task joint_task_config.json
# Offline:
OPENBLAS_NUM_THREADS=1 .venv/bin/python experiment.py --controller belief-joint --task joint_task_config.json
# Matched-model implementation comparison:
OPENBLAS_NUM_THREADS=1 .venv/bin/python compare_joint_mpc.py
```

The regular launch still selects the previously validated pause controller. Joint
optimization is an explicit experimental mode, and its compute time is reported
without a real-time claim. The ordinary CLI uses the default sensing scenario;
the matched study explicitly tests nominal sensing and stronger 6× noise with a
1.2-second outage, seeds 7 and 10. Do not pool different protocols.

Default weights and smoothness parameters are in `joint_mpc_config.json`. The
comparison manifest freezes source and settings. `outputs/joint_mpc_v1` contains
the matched-model outcomes and a same-belief optimization probe. The working
controller was archived before these changes under `outputs/before_joint_optimization`.

## Validation and remaining research

Tests cover complete objective/constraint derivatives, covariance changes under
candidate actions, unchanged online belief during candidate evaluation, agreement
with the augmented recursion, feedback delay, field-of-view edge derivatives,
nominal post-release equivalence, and motion changes from perception costs. The
large-weight perception test is a mechanism check, not evidence of paper-level
performance; default-weight same-belief changes are reported separately.

This makes motion and future covariance jointly optimized in the chosen model.
It does not resolve calibration, full pose/robot-state uncertainty, camera error
correlation, the known-grasp task limitation, PAS-MPC fidelity, or real-time speed.
Closed-loop effectiveness must be demonstrated independently of derivative tests.
