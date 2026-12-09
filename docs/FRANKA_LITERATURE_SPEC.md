# Shared Franka comparison with a published output-feedback planner

Question: how does our existing directional MPC compare with an adaptation of a
verified published stochastic MPC formulation on the same manipulation task?
This is a matched planner comparison, not an original-paper reproduction or a
ranking against all contemporary state-of-the-art methods.

## Reference and attribution

The selected reference is [Messerer, Baumgaertner and Diehl, 2023](https://arxiv.org/abs/2209.07973),
using the [MIT-licensed author code](https://github.com/fmesserer/ofsmpc), pinned
at 6c94ee56a0cfd0b7195c8e2d9e6c948b9a8ff87e. Its original mobile-robot
experiment was already reproduced separately. Here, the author augmented
state/estimation-error covariance recursion, future feedback-gain optimization,
expected Gaussian violation penalties and first-action receding-horizon policy
are retained. Robot dynamics, sensors, objectives and physical constraints are
necessarily adapted to the public Franka task.

Both methods use **our** capture-time local-grasp filter, timestamp replay,
observation-pause wrapper and post-release continuation. The experiment therefore
compares transport planners under a shared estimation/execution stack; it does
not compare an original author end-to-end estimator with our end-to-end system.
The published method is a relevant verified reference, not a demonstrated
current best performer on this robot.

## Shared task and information

- Identical Panda assets, dynamic MuJoCo plant, welded unknown translational
  grasp, two synthetic pose cameras, table, object, goal and 180 mm passage.
- Same reference waypoints, 0.6 s horizon with six 0.1 s steps, velocity limits,
  deterministic joint/hand/ceiling geometry, and nominal tracking-cost weights.
- Same current encoder and delivered camera information. Neither planner reads
  hidden grasp, true object state, contacts or future fault schedules.
- Same shared current estimator and release continuation. The new full-arm and
  recovery variants from the negative feasibility pilot are not used.
- Same evaluator, 18 s timeout, 10 mm final XY placement tolerance, through-gate
  traversal test, collision accounting and strict zero-final-rejection criterion.
- Same nominal 100 ms computation budget is reported. Physics pauses during
  solves; the budget is not enforced as real-time actuation or a proof of timely
  stopping. Backend construction/compilation is reported separately.

The 180 mm opening is chosen before fresh outcomes because previous controllers
were feasible there. First validate a functioning reference transfer; a 140 mm
stress extension requires another frozen protocol. No results from the new seeds
are used to select the fixture or tune either controller.

## Deliberate method differences

Our directional controller uses the original hard object clearance proxies and
the nominal horizon risk parameter 0.05. It freezes a full horizon/displacement
empirical covariance forecast inside each solve and does not credit future
camera acquisitions.

The reference state is [seven joint angles, three local grasp-offset components].
The mean uses the same nonlinear FK, joint integrator and rigid-grasp model.
Current object covariance matches the shared posterior, expressed in local grasp
coordinates; joint encoders are exact for both controllers.
Joint process covariance maps the frozen empirical **first-horizon** tool-error
covariance through a damped Jacobian inverse and repeats it independently.
Grasp diffusion uses the same public random-walk assumption. This Markov model
does not preserve the empirical table's correlations or its full horizon bins;
any performance difference cannot be attributed solely to feedback optimization.

Future output consists of encoders and the object position. Public camera FK,
FoV and geometric noise determine the fused future position precision. Camera
speed is approximated from reference joint velocity. The reference credits
instantaneous geometrically available future observations. It does not predict
hidden noise multipliers/dropout windows or model in-flight delayed frames.
The combined-fault condition is an extension outside that original instantaneous
sensing assumption, not a native delay-aware literature guarantee. Both current
filters still receive actual delayed data through the same timestamp replay.

The reference uses the author's **soft expected violation penalties** for
object/walls and object/table, with the same geometric proxies/margins. It does
not apply our 5% hard chance bound. Joint limits, hand sphere, ceiling and nominal
velocity limits are hard constraints for both. The reference adds expected
quadratic costs using first-order pose linearization, plus the author feedback
and control-violation regularization. Mean tracking costs match numerically.
The formulations have different risk semantics; they are compared on common
physical task outcomes, not claimed to have equal probabilistic guarantees.

After release, both use the project's same deterministic continuation. Belief
logs for the reference retain counterfactual project margins, explicitly labeled
as such. Actual reference covariance/gains/acceptance are in author_optimizer.json.

## Numerical implementation and validation

Author files stay unchanged. A local namespace runs their Python operations with
CasADi MX matrix graphs; the original small-problem objective, constraints and
covariance recursion are checked against SX. The larger problem is condensed by
integrating the nominal states and the exact author augmented covariance
recursion. Covariance is not independently optimized as a free matrix. Variance
slacks are eliminated at max(projected variance, epsilon), which is optimal for
the nondecreasing expected ReLU penalty with zero beta regularization. Every
future feedback-gain entry remains free.

The exact-encoder Kalman gain is evaluated by conditioning on joint measurements
first, then solving the three-dimensional grasp update. All optimized feedback
entries remain free. Unit checks compare this specialization against the generic
author recursion over multiple steps; every accepted candidate additionally
checks that generic recursion numerically (maximum residual <=1e-8).
Kalman orthogonality allows propagating estimate covariance V and grasp-error
covariance P, reconstructing Sigma=[[V+P,-P],[-P,P]] with zero joint-error blocks.
The objective is evaluated in those reduced coordinates. Tests compare its
value, expanded constraints, propagated covariance and derivatives with the
full author transcription for nonzero feedback gains.

The implementation verifies the expanded candidate against the original author
transcription plus shared hard constraints. It rejects nonfinite or materially
indefinite covariance, nonconvergence and violation above the unchanged 1e-5
feasibility tolerance. Feasible iteration-limited candidates remain failures.
Finite-horizon Riccati gains initialize the optimizer; subsequent gains shift
from accepted plans. Gain coordinates are scaled invertibly for conditioning.
Exact Lagrangian Hessians use mapped batches of analytic Hessian-vector products
to keep generated derivative code bounded; no finite differences are used.
The IPOPT cap, stationarity tolerance, derivative mode and compiler flags are
public in configs/franka_reference_config.json; SLSQP retains its original settings.
Iterations of different solvers are not equivalent compute budgets.

Generated derivatives may be compiled before episodes and reused sequentially
within each process for identical public fixtures/settings. This cache stores numerical functions,
not episode estimator histories or gain warm starts. It is not reentrant within
a process. Independent workers inherit private copies after the numerical gate.
All episodes reset means, covariances and initialization. Online timing excludes
precompilation; report actual and template construction times separately.

Development reserves retired 901/1001 and short incomplete integration runs.
Before the held-out pilot, require five sensor-driven commands to converge,
meet feasibility/covariance checks and produce no observed contacts on retired
901/1001. This 0.5 s diagnostic is intentionally incomplete, not a performance
success. A failed gate preserves its evidence and prevents starting fresh
controller trials. Its effective settings, source snapshot and hashes are saved
at the study output's `_precheck` sibling. The same compiled functions may then
be reused; episode estimator/primal/gain initializations still reset.
Initial large transcriptions exposed nonphysical covariance iterates; direct
propagation removes that representation problem. Limited-memory runs also
exposed convergence failures. Those are development evidence, not superiority
results; preserve their logs and snapshots. Do not tune after fresh evaluation.

## Fixed fresh pilot

Twelve episodes: two methods, nominal and unchanged combined noise/delay/dropout
conditions, and three paired draws 1601/1701, 1602/1702 and 1603/1703. This is
only three independent grasp draws reused across two sensing conditions.
Nominal sensing is the primary transfer check; combined faults are an extension.
No process forces or additional risk sweep. Shared random seeds supply matching
standardized camera draws; geometry-dependent noise/visibility may differ as
trajectories diverge.

Before trial 1, hash and snapshot all production code, configs, this protocol,
tests, runtime requirements, frozen motion model and every pinned author source.
Check reset clearances for every actual grasp draw. Three independent seed pairs
run in separate Linux processes pinned to disjoint logical CPUs, with one
BLAS/OpenMP thread per process. The methods and conditions execute serially
within each pair, with method order balanced across seed/condition. The manifest
records assigned CPUs and whether distinct physical cores could be verified.
Shared MJCF build/load is protected by a file lock. No other experiment/test
jobs are launched during the pilot. Shared cache/memory contention still limits
claims about isolated runtime or worst-case execution. Per-pair resource timeout
is 3000 s; preserve any finished results and count unfinished cases as failures
with unknown full-run collision outcome. Keep all exceptions, rejected solves
and incomplete runs in denominators. Changed
manifests reject resume; do not mix versions.

Report task completion/placement, strict success, contacts/penetration, valid
passage, completed placement-error denominators, path length, estimation error,
all solver rejections, reference convergence/covariance checks, compute and
100 ms deadline misses. Also report full update overruns from trajectory.csv
and the original strict successes with zero recorded full-update overruns.
This additional offline budget metric does not replace the original success
definition or establish real-time scheduling. Use paired per-seed outcomes. An incomplete run without
contact has an unknown full-run physical outcome, not safe completion. Do not
claim SOTA superiority from a poorly converged adaptation or from soft/hard risk
semantics, different process-model assumptions, or a runtime trade-off.

All covariance and collision models remain under-validated. Synthetic poses do
not reproduce image inference or rendered occlusion. No stability, continuous
collision-risk or safe-braking guarantee transfers automatically to this task.

## Reproduction

Use an optional environment, leaving the main runtime unchanged:

```bash
python3.12 -m venv .venv-franka-benchmark
.venv-franka-benchmark/bin/python -m pip install -r requirements-franka-benchmark.txt
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m unittest tests.test_franka_reference -v
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.experiments.compare_franka_literature
```

JIT needs a C compiler. Locally, an isolated overlay reuses the existing pinned
main runtime plus CasADi 3.7.2; no main-environment packages are changed. Runtime
versions are recorded in the study manifest. Output is outputs/runs/franka_literature_v1;
choose a fresh output for a rerun or use --resume with an identical manifest.

## Version 2: regularized transfer pilot

Version 1 was manually interrupted and remains an incomplete setup diagnostic;
see `results/franka_literature_setup_diagnostic_v1/STATUS.json`. Missing or
unattempted cases are not controller task failures.

Version 2 uses `franka_literature_v2_study_config.json` and
`franka_reference_v2_config.json`: fresh paired grasp seeds 1801/1802 and sensor
seeds 1901/1902, nominal and combined faults, two methods, eight episodes total.
Two paired workers use distinct physical cores and balanced method order.
This is a small exploratory pilot, not a statistically powered superiority test.

The reference keeps full future feedback-gain optimization and the original
augmented covariance recursion. Expected violation penalties now use variance
`projected_variance + variance_floor`, with floor 1e-6, instead of the pointwise
minimum `max(projected_variance, variance_floor)` used in version 1. For a
positive-semidefinite covariance, this is a feasible conservative choice of the
author's variance slacks, but restricts their optimization: it is a **regularized
adaptation**, not the exact unconstrained author optimum. The floor contributes
1 mm standard deviation to position-constraint projections and 0.001 rad/s to
control projections before combining variances. It is a numerical penalty
regularization, not an identified camera noise variance or collision guarantee.
Both the floor and transcription changed during development; improved convergence
cannot be causally attributed to only one of them.

This option removes the variance-clipping kink; geometric field-of-view and
box-distance branches remain. The unmodified author objective/constraints and
generic covariance equations still validate every accepted candidate. Tests
also check objective agreement for the chosen regularized slacks and their
conservatism against the minimum feasible slacks at fixed controls/gains.
Explicit variance variables are an alternative development option, validated
numerically, but a JIT compilation attempt was aborted for memory use before
any episode; this option is not used in the pilot.

IPOPT retains 400 iterations and 1e-6 tolerance; it additionally has a 30-second
CPU-time cap per solve. Nonconverged candidates remain rejected. This cap is a
diagnostic resource bound, not the shared 100 ms online budget. Exact derivatives
use GCC `-O1 -fno-inline`; compilation is excluded from online timing and logged.

The admission gate now requires a **complete nominal task with strict success**
on retired 901/1001, no observed contacts, no final rejected solves and valid
covariance/residual checks for all reference updates. This replaces the
insufficient five-command gate. Fresh trials do not begin if the gate fails.
Current estimation, pause/release logic and the two methods' deliberately
different process/risk models remain as described above.

Each paired worker has a 900-second resource cap. Every case records whether it
finished, was interrupted, was not attempted or raised an execution error.
Only finished episodes enter outcome summaries and pairs. Unfinished coverage
must be reported separately and prevents interpreting a partial cohort as the
planned eight-trial comparison. A finished episode that times out in simulation
or rejects solves is still a measured failed trial, not an unattempted case.
