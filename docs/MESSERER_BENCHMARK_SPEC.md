# External benchmark: Messerer et al. original robot example

Question: on an independently designed literature task, do the project's
clearance projections improve the safety/performance/compute trade-off?

Source: [Messerer, Baumgärtner and Diehl](https://arxiv.org/abs/2209.07973),
Section IV, and [original code](https://github.com/fmesserer/ofsmpc), pinned commit
`6c94ee56a0cfd0b7195c8e2d9e6c948b9a8ff87e`. Selected MIT-licensed numerical
modules are bundled unmodified in vendor/ofsmpc. The source code is authoritative
for implementation details; parameters and sources are snapshotted before runs.

## Original experiment and reproduction boundary

The author example is a nonholonomic robot with state [rx, ry, heading], speed
and yaw-rate controls, a 3 s horizon and ten 0.3 s RK4 steps. Start mean is
[4,2,pi], initial covariance diag([0.1²,0.1²,(pi/100)²]). Process scales are
[0.1,0.1,pi/100]; measurement base scales [0.01,0.01,pi/100], multiplied by
1+10*(sqrt(ry²+0.01²)-0.01). Speed/yaw-rate bounds are ±3 and ±pi/2.
The task moves left while penalizing violations of rx>=0. Original nominal,
open-loop stochastic and output-feedback stochastic solvers are used directly.
The latter optimizes future feedback gains and uses expected constraint-violation
penalties, not our nominal 5% chance constraint. State-feedback MPC is omitted,
as in the paper's main three-controller comparison. The public example script
currently defaults to one rollout; we use 20 paired rollouts as described for
the paper's plot, with 20 closed-loop steps each.

This is a source-level reproduction using newer pinned dependencies, fresh
random draws and a headless diagnostic runner. It is not a bit-for-bit recreation
of the published figure. Original binary results are not loaded or reused.

## Transferred project mechanisms

Two additional variants use the same author output-feedback solver, cost,
optimized feedback, covariance dynamics, EKF, dynamics and sensing. They add
hard constraints rx[k]>=z*sqrt(projected_variance[k]) at all ten future nodes.
The shared nominal horizon budget is 0.05, divided by ten state inequalities.
Direction uses Cxx; spectral uses lambda_max(Cxy), where Cxy is the 2x2 position
block. Heading variance is excluded to avoid mixing radians and meters.
A numerical variance floor matches the author's epsilon_var=1e-4. Original
soft state/control penalties and nominal control bounds remain in place.

These are explicitly **mechanism transfers**, not our complete Franka controller:
no uncertain grasp, learned motion-error table, camera pause or grasp filter is
used. The covariance model and optimized feedback originate from the reference
method. Thus this study cannot establish superiority of our complete controller
or novelty of output-feedback propagation. It tests whether adding our clearance
rules helps this task. It also differs in hard versus soft state-constraint
semantics; any gain must be assessed alongside progress, cost and runtime.

## Fixed evaluation before outcomes

Five methods, 20 fresh seeds 1101..1120, 20 steps each: 100 episodes. Every method
receives identical standard-normal initial/process/measurement draws per seed.
No additional noise, dropout or delay is introduced into the primary reproduction.
Such extensions require a separate frozen study with both models treated equally.
Parameters, gains regularization, costs and solver tolerances are not tuned to
final outcomes. Quiet IPOPT output is the sole backend-option change.

Initial guesses follow the original script: stationary nominal reference;
uncertainty-aware methods initialize from the same nominal open-loop solution.
Every episode resets those guesses; no preceding seed's solution carries over.
Both baseline and transfer methods use original warm-start shifting thereafter.

Primary outcomes are full-run boundary violations rx<0 and complete execution
without violations or solver failure. Continue after physical violations, as in
the original plotting experiment, and retain every solver failure. An incomplete
trajectory without an observed violation has unknown full-run physical outcome;
it is never counted as safe completion. Report minimum rx, final rx and |ry|,
realized original task cost and penalty-inclusive cost, position estimation error,
solve time and 300 ms deadline misses. Failed partial paths are excluded from
completed-cost averages and have explicit denominators. Safe-completion rates
include Wilson 95% intervals; paired per-seed differences are retained. Do not
claim improvement from safety alone if task progress or cost worsens.

The simulator advances only after solves; recorded runtime does not establish
scheduled real-time behavior. Gaussian linearization and horizon allocation do
not establish true nonlinear closed-loop or episode risk bounds.

## Reproduction

Use a separate environment; the main MuJoCo runtime stays unchanged:

```bash
python3 -m venv .venv-literature
.venv-literature/bin/python -m pip install -r requirements-literature-lock.txt
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-literature/bin/python -m unittest tests.test_messerer_benchmark -v
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-literature/bin/python -m perception_mpc.experiments.compare_messerer
```

Outputs are versioned under outputs/runs/messerer_comparison_v1. Use a new
output for changed inputs, or --resume only with an identical manifest.
