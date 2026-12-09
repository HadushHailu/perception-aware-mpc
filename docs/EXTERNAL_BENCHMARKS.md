# Comparing against the literature on its own tasks

The earlier internal comparisons establish differences among our own controllers.
They do not establish improvement over published methods. An external comparison
needs a reproducible original task, a verified reference implementation, and an
honest accounting of how our robot-specific components transfer.

The current order is **fixed-base arm comparisons first, mobile robots later**;
see the [platform comparison plan](FIXED_BASE_COMPARISON_PLAN.md). Select the
original arm experiment within a paper, rather than assigning one platform to
all its experiments. Candidate selection does not imply implementation admission.

The [independent source/fidelity audit](INDEPENDENT_COMPARATOR_AUDIT.md) now
governs selection. The earlier [bounded version-1 design](FIXED_BASE_STUDY_V1.md)
included only CC-VPSTO externally and requires revision before execution.
Patil's arm MPC is the first belief-space admission candidate; additional
references are not automatically appended to the old case matrix.

## First fixed-base candidate: CC-VPSTO

[CC-VPSTO's April 2026 revision](https://arxiv.org/html/2402.01370v4) includes a
Franka conveyor-crossing experiment with stochastic obstacle motion. Start the
artifact audit and simulation reconstruction there. Preserve the native
uncertainty model and waiting option before adding common camera faults. A shared
obstacle-prediction interface is needed to compare our controllers on this task;
matching the robot alone is insufficient. No complete CC-VPSTO implementation
has been admitted in this repository yet.

## Existing mobile benchmark: retained for Phase II

[Messerer et al.](https://arxiv.org/abs/2209.07973) supplies a compact original
robot example and [author code](https://github.com/fmesserer/ofsmpc). We pin and
run those sources, then append the project's clearance projections to the
reference output-feedback formulation. See [protocol](MESSERER_BENCHMARK_SPEC.md)
and [findings](MESSERER_BENCHMARK_RESULTS.md). This tests a mechanism on an
independent nonholonomic mobile-robot task. It does not port the whole Franka
controller. The full mobile controller transfer belongs to the later phase.

## Supplementary shared Franka task: mobile-origin planner adaptation

The [shared-task protocol](FRANKA_LITERATURE_SPEC.md) compares our directional MPC
with an adaptation of the pinned Messerer output-feedback planner on the same
Franka passage/placement scene. Both use the project's current grasp estimator,
pause wrapper and release continuation. The reference retains optimized feedback
and augmented covariance, with a verified conditional numerical representation.
It uses expected violation penalties and an explicitly different Markov process
model. These differences are recorded; this is not an original-paper reproduction
or a broad contemporary SOTA ranking. Retain it as supplementary cross-domain
evidence; it does not replace a reference with an original fixed-base arm task.

## Conditional second arm comparator: Filter-Aware MPC

[Kayalibay et al.](https://proceedings.mlr.press/v211/kayalibay23a.html) includes
a two-link arm with an occluded observation region. The [author preprint,
Appendix H.4](https://arxiv.org/html/2304.10246v1#A8.SS4) specifies a Brax reacher,
actuation noise, a bootstrap particle filter, a random-search planner and a
learned trackability critic. Replacing this with a MuJoCo arm and EKF would be
an adaptation, rather than reproducing the experiment.

Before claiming a faithful arm comparison, pin the original Brax model/version,
reproduce the observation mask and target-sampling restriction, implement and
validate the reference particle filter/planner/learned critic, then use the same
training budget and held-out evaluation targets for each learned variant.
Verify the arm evaluation count separately: the official paper's preceding
navigation section reports 100 rollouts of 200 steps, which must not be assumed
to specify the arm experiment. Preserve the original arm cost and outcome
definitions before adding delay/dropout extensions.

A public implementation link was not located in the primary paper/proceedings
pages inspected here. That does not prove none exists. Training assets and model
version remain reproduction questions; do not invent their values or call a
handwritten visibility penalty the published learned-trackability method.

## Additional sensing-discontinuity comparison: Patil et al.

[Patil et al.](https://rll.berkeley.edu/~sachin/papers/Patil-ICRA2014.pdf)
contains planar reaching with a fixed or movable camera. Its method includes
sensing-domain continuation and Gaussian truncation when measurements are absent.
Recreating only its drawing would not reproduce its estimator or planner.
Before a quantitative comparison, recover exact arm/camera geometry and initial
beliefs, solver parameters and evaluation protocol, and validate the continuation
and truncation implementations. Unspecified parameters must be listed explicitly.

## Criteria for a defensible improvement claim

1. Reproduce original reference behavior and report deviations from published
   implementation, dependency versions and hardware.
2. Freeze development choices before fresh evaluation. Use paired initial states
   and exogenous disturbances; share sensor information and model access fairly.
3. Keep original task metrics alongside collision, estimation, feasibility and
   runtime outcomes. Better safety at the expense of no task progress is a trade-off.
4. Retain all failures and report uncertainty. Separate native task reproduction
   from additional delay, dropout and noise severity sweeps.
5. Describe which components are from the reference and which are ours. A gain
   from reference feedback/covariance machinery cannot be attributed to our full
   manipulation controller without testing that controller.

These selected works are relevant references from our earlier review; their age
alone does not justify calling them the current best-performing methods. A claim
against the contemporary state of the art additionally needs an updated search
and appropriate recent comparisons before submission.

## Completed shared-Franka transfer pilot

The [version-2 results](FRANKA_LITERATURE_RESULTS.md) contain eight finished
matched episodes, with a full-task admission gate and fresh paired seeds. Both
controllers completed all four trials without recorded collisions or rejected
solves. Our directional controller used about 28.5 times less logged optimizer
time in this implementation. The reference uses conservative variance
regularization, documented separately from the exact author formulation.
Interrupted version-1 data and retired-seed numerical tuning remain separately
archived. Small sample size, different risk/process assumptions and paused
physics preclude general SOTA or physical safety claims.
