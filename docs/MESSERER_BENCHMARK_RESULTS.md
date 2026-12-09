# Original literature-task comparison: Messerer et al.

The directional transfer matched the author output-feedback method at 19/20
completed runs without boundary violations. Spectral transfer achieved 17/20
and was slower. This experiment does not demonstrate an overall improvement.

We implemented and ran an external benchmark with pinned original author code.
This compares three original solvers with two transfers of our clearance rules
onto the author's output-feedback formulation. It does **not** compare our full
Franka manipulation controller against a fully ported literature controller.

The [paper](https://arxiv.org/abs/2209.07973), Section IV, and
[author repository](https://github.com/fmesserer/ofsmpc) define the original robot
experiment. Exact parameters, source commit and adaptations are documented in the
[predeclared protocol](MESSERER_BENCHMARK_SPEC.md). The author modules remain
unmodified. Current dependency versions and new random draws mean this is not a
bit-for-bit recreation of the published figure.

## Results on the original task

100 episodes: 20 fresh paired seeds per method, 20 closed-loop steps each. All
methods share initial/process/measurement draws. No extra dropout, delay or noise
regime was added. The task rewards leftward progress while penalizing crossing
the x=0 boundary; this is not a fixed-target placement task.

“Safe completed” below means all 20 steps completed without any observed rx<0.
It is an empirical outcome label, not a certified safe controller. An incomplete
rollout without a violation has an unknown full-run physical outcome and is
counted as an unsuccessful completion. Costs average completed runs only.

| Method | Completed | Without boundary violation | Observed violation runs | Solver failures | Penalized cost (completed mean) | Mean solve (ms, completed runs) |
|---|---|---|---|---|---|---|
| Author nominal MPC | 20/20 | 2/20 | 18 | 0 | 564.137 (n=20) | 8.1 |
| Author open-loop SMPC | 20/20 | 19/20 | 1 | 0 | 16.344 (n=20) | 17.3 |
| Author output-feedback SMPC | 19/20 | 19/20 | 0 | 1 | 13.374 (n=19) | 781.0 |
| Author OF + project spectral rule | 17/20 | 17/20 | 0 | 3 | 13.584 (n=17) | 1146.8 |
| Author OF + project directional rule | 19/20 | 19/20 | 0 | 1 | 13.366 (n=19) | 774.7 |

The penalty-inclusive realized cost is the original sum of rx over the executed
states, plus 1e-6 times squared applied controls, plus 1000 times negative rx
violations after the start. Smaller is better only alongside complete execution.
Partial failed paths have no completed-cost value. Per-seed rows retain both the
task-only and penalty-inclusive cost, minimum rx, final rx, final |ry|, estimation
error, solve timings, deadline misses and failure statuses.

## Timing including failed attempts

The table above conditions runtime on completed episodes. The following pooled
solve timings include every attempted solve, including unsuccessful attempts;
this exposes the computational cost of failures. The command period is 300 ms.

| Method | Attempted solves | Mean (ms) | P95 (ms) | Deadline misses | Failed solves |
|---|---|---|---|---|---|
| author_nominal | 400 | 8.1 | 10.4 | 0 | 0 |
| author_open_loop | 400 | 17.3 | 34.2 | 0 | 0 |
| author_output_feedback | 389 | 852.2 | 1107.8 | 388 | 1 |
| of_project_spectral_xy | 366 | 1305.1 | 1470.3 | 366 | 3 |
| of_project_directional | 382 | 820.6 | 1099.3 | 381 | 1 |

See `runtime_all_attempts.json` for return statuses and maximum times.

## Matched differences against the author output-feedback solver

Differences are candidate minus reference; cost/runtime comparisons include only
pairs in which both methods completed. Completion differences include every seed.

| Transfer | Matched seeds | Paired completed costs | Mean penalized-cost difference | Mean solve-time difference (ms) | Completion-without-violation difference (episodes) |
|---|---|---|---|---|---|
| Author OF + project spectral rule | 20 | 16 | +0.146826 | +329.4 | -2 |
| Author OF + project directional rule | 20 | 18 | -0.000649 | -3.2 | +0 |

Completion-without-violation Wilson 95% intervals:

- Author nominal MPC: 2.8%–30.1%.
- Author open-loop SMPC: 76.4%–99.1%.
- Author output-feedback SMPC: 76.4%–99.1%.
- Author OF + project spectral rule: 64.0%–94.8%.
- Author OF + project directional rule: 76.4%–99.1%.

## Interpretation and limitations

The comparison does not establish that our work is better than the literature.
The original output-feedback formulation already predicts information-dependent
uncertainty and optimizes future feedback. The transferred directional rule uses
that reference covariance model; any outcome cannot be credited to a full port
of our estimator or manipulation controller. Adding a nominal chance constraint
to a strong reference controller need not improve it.

The original expected-violation penalty can already prefer separation larger
than the added chance requirement. Check the saved constraint activity instead
of inferring a benefit simply because chance constraints are present. Spectral
position tightening can also add conservatism in the irrelevant y direction.

For Author OF + project spectral rule, 3035/3630 logged accepted-plan nodes had chance slack <=1 mm; the smallest slack was -9.17e-6 mm (numerical tolerance).

For Author OF + project directional rule, 0/3810 logged accepted-plan nodes had chance slack <=1 mm; the smallest slack was 4.529 mm.


Safety differences alone are not improvement if progress, cost, failure rate or
computation worsens. Twenty paired seeds give broad uncertainty; the Wilson
intervals do not account for all model/solver choices. No Gaussian horizon budget
is interpreted as a validated nonlinear closed-loop/episode collision guarantee.

The original solver emitted derivative-evaluation NaN warnings during some NLP
iterations under CasADi 3.7.2. We retain its sources, default numerical tolerances,
return statuses and complete run log rather than hiding or tuning away failures.
Matching our runner to the original simulator validates the execution adapter;
it does not prove numerical equivalence with the authors' older CasADi 3.5.5.
The directional failure reported Infeasible_Problem_Detected; this is a local
solver return status, not a proof that the underlying task is infeasible. The
reference and spectral failures exhausted iterations. Solver failures and
300 ms deadline misses remain outcomes. The simulator pauses
while computing, so completed trajectories do not establish real-time execution.

## Reproducibility and next comparison

Seven optional benchmark checks passed, including agreement with the original
simulator for nominal and output-feedback trajectories/controls/EKF covariances,
unchanged objective and original-constraint prefixes for the added variants,
correct position-only projections and failure accounting. The separate main
MuJoCo suite passed 81 existing checks; optional tests are skipped there.

A post-run check also reproduced exactly the first optimal control from each
unmodified native backend (nominal, open-loop and output-feedback), with the
same library versions and initial guesses. The comparison is saved in
`native_backend_check.json`; it does not test the authors’ older dependencies.

The archive audit checked 79 source hashes, 13 unmodified author files, all 100 report rows, 1932 saved plant/EKF transitions and 7440 added-constraint nodes. Initial states and shared noise hashes match across all 20 five-method seed groups.


![External benchmark comparison](../results/messerer_comparison_v1/figures/comparison.png)

The next task-specific comparison should reproduce the two-link occluded reacher
from Filter-Aware MPC, with its original estimator/planner/training protocol,
then compare a documented port of our controller. See the
[external benchmark plan](EXTERNAL_BENCHMARKS.md). Additional camera-delay/dropout
experiments must be a separate frozen extension, with both methods given the same
information and sensor assumptions. Do not weaken the reference to create a win.

Evidence: [report](../results/messerer_comparison_v1/report.json),
[paired differences](../results/messerer_comparison_v1/pairs.csv),
[audit](../results/messerer_comparison_v1/audit.json),
[constraint activity](../results/messerer_comparison_v1/constraint_activity.json).
The archive contains every episode, shared draw file, original source snapshot,
manifest, dependency versions and logs. Plot with
`python -m perception_mpc.analysis.plot_messerer` in the optional environment.
