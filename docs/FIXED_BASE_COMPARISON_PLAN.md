# Fixed-base first, mobile robots later

**Decision:** 8 December 2026. Develop and evaluate the fixed-base arm comparison
first. Keep the later mobile study separate. This document records the order and
admission requirements; it does not report new comparative results or launch runs.

**Selection update:** the [independent comparator audit](INDEPENDENT_COMPARATOR_AUDIT.md)
now takes precedence over the candidate ordering below. Patil's fixed-arm
belief-space MPC is the first admission candidate. The v1 design is preserved
but needs revision before execution; no new method is admitted by a shortlist.

**Version-1 execution scope:** the [complete fixed-base protocol](FIXED_BASE_STUDY_V1.md)
now specifies four methods, two tasks, five conditions, 800 evaluation episodes
and at most 32 development episodes. It is authoritative over this earlier
shortlist. Filter-Aware MPC, Patil and Enwerem are deferred, not automatic extra
experiments. Implementation/admission is pending; design lock is not run readiness.

## Phase I: fixed-base manipulation

Use the existing fixed-base Franka Panda setup for our manipulation study. Compare
our Gaussian chance-constrained controller and joint belief controller, with
deterministic and isotropic-buffer internal controls, against methods with an
original fixed-base arm experiment. Classify individual experiments: a paper can
contain both arm and mobile-robot examples.

### External comparator shortlist

| Order | Original arm experiment | Role and implementation status |
| --- | --- | --- |
| First candidate | [CC-VPSTO, April 2026 revision](https://arxiv.org/html/2402.01370v4), Section 6.3 and Appendix 12.3: Franka crossing a conveyor with a stochastically moving box | Primary chance-constrained planning candidate. Artifact/license audit and native-task reconstruction are pending; no CC-VPSTO controller is implemented here yet. |
| Conditional second | [Filter-Aware MPC](https://proceedings.mlr.press/v211/kayalibay23a.html): two-link arm with an unobserved region | Information-aware comparison. Requires the original particle filter, learned trackability critic, training protocol and arm model. A seven-joint Franka transfer must be labeled an adaptation. |
| Historical mechanism reference | [Patil et al., 2014](https://rll.berkeley.edu/~sachin/papers/Patil-ICRA2014.pdf): three-link arm with sensing-domain discontinuities | Optional belief-space reference, including no-measurement belief treatment. A movable camera in this experiment does not imply a mobile robot base. Not a contemporary SOTA claim. |
| Optional recent manipulation candidate | [Enwerem et al., September 2026 revision](https://arxiv.org/html/2604.03868v2): MuJoCo stowing with latent geometry uncertainty | Audit robot assets, implementation and uncertainty assumptions before admission. Its contact-rich task and CVaR/MPPI formulation differ from our welded-grasp transport task. |

Prioritize reproducibility over the number of comparators. Public author code for
CC-VPSTO and Filter-Aware MPC was not identified in the primary pages inspected;
availability is unresolved. The artifact audit must distinguish the complete
method from any underlying optimizer library. Record version, license, model,
dependencies and every unspecified parameter. An independent implementation from
the paper must be identified and validated as such.

### First benchmark: CC-VPSTO arm task

1. Pin the paper revision and locate available artifacts. Extract a parameter
   table with source locations and explicitly unresolved values before coding.
2. Reconstruct the arm conveyor task in simulation. Preserve the end-effector
   geometry, restricted crossing routes, waiting option and stochastic obstacle
   process described by the paper. Reconstructing a hardware experiment in MuJoCo
   is a simulation reconstruction, not a hardware replication.
3. Implement or integrate the full confidence-bounded sampling constraint and
   via-point trajectory optimizer. Validate the finite-sample construction,
   trajectory evaluation, waiting behavior and obstacle-model sampling before
   comparing controllers. Ordinary VP-STO alone is not CC-VPSTO.
4. Transfer our controllers onto that same task. This needs a shared dynamic
   obstacle prediction interface: CC-VPSTO's native obstacle-motion uncertainty
   differs from our present hidden-grasp and camera uncertainty. Give planners
   samples or moments derived from the same public prediction model; withhold
   realized future obstacle motion from all controllers.
5. Preserve native sensing and uncertainty assumptions in the first comparison.
   Add noisy, delayed and missing observations only in a separately specified
   common extension. Match current information, estimator access, task choices,
   limits and fallback behavior; disclose unavoidable formulation differences.
6. Retain original task measures alongside completion, collision exposure,
   clearance, waiting/progress and computation. A conveyor crossing has no
   placement endpoint, so placement error belongs to the later transport/placement
   transfer. Compare risk/performance curves: a joint-horizon sampling constraint
   and local Gaussian margins do not have equivalent risk merely because their
   numeric thresholds match.

An arm benchmark with stochastic obstacle motion alone does not test active camera
information gathering. Use the matched sensing extension or a separately admitted
arm sensing task for that question. Do not interpret missing joint-belief benefit
in a task with no useful sensing choices as a general conclusion.

### Execution order and admission

- [x] Separate fixed-base and mobile study scopes and classify existing results.
- [x] Verify that the first candidate has an original Franka arm experiment.
- [ ] Complete the CC-VPSTO artifact and parameter audit.
- [ ] Reconstruct and validate its native arm task and full reference method.
- [ ] Add the shared obstacle-prediction interface and transfer our controllers.
- [ ] Complete physical and numerical admission on retired development seeds.
- [ ] Specify and validate the matched sensing-fault extension.
- [ ] Freeze configurations, independent evaluation seeds, risk/compute budgets,
  paired analysis and media-selection rules before the evaluation batch.

Current manipulation admission remains open. The information-choice task exposed
gripper overlap and joint CPU-limit failures; the subsequent opt-in geometry
repair has not yielded an admitted full comparison. Completed deterministic and
frozen-Gaussian repair trials missed the 10 mm placement tolerance. A diagnostic
joint run with a larger CPU allowance was stopped, so it supplies no completed
result. Preserve these outcomes and finish the relevant geometry, placement and
solver gates before collecting confirmatory manipulation comparisons. See
[development findings](INFORMATION_CHOICE_RESULTS.md) and
[repair protocol](GRIPPER_SOLVER_REPAIR.md).

Report paired success/collision differences, task accuracy, uncertainty coverage,
solver failures and runtime distributions with uncertainty intervals. Include
training and compilation costs separately. Apply the broader
[paper study protocol](PAPER_STUDY_PLAN.md) after the task and comparator are
admitted; its provisional episode counts are not a frozen batch specification.

## Existing comparisons and their place

| Existing work | Platform and interpretation | Role now |
| --- | --- | --- |
| Our Franka controller pilots | Fixed-base arm; internal comparisons | Phase I development evidence, with their recorded limitations |
| Messerer planner adapted to Franka | Fixed-base execution of a method whose original example is mobile | Supplementary cross-domain transfer; does not satisfy the fixed-base-origin primary comparator slot |
| Messerer original-task reproduction | Nonholonomic planar mobile robot, with project clearance projections added in transfer variants | Retained Phase II foundation; not a test of our full Franka controller |

Keep historical configurations, results and method identities unchanged. Reordering
the roadmap does not invalidate or relabel an earlier experiment as a new result.

## Phase II: mobile robots

After Phase I evaluation and analysis, use
[Messerer et al.'s original mobile-robot example](https://arxiv.org/html/2209.07973v3)
and the [pinned author-code reproduction](MESSERER_BENCHMARK_SPEC.md) as the first
mobile reference. Port the applicable Gaussian tightening and joint-belief
mechanisms to the common mobile dynamics and observation model; document all
arm-specific mechanisms that are omitted or replaced. The existing clearance
projection transfer uses reference covariance/feedback machinery and cannot be
renamed a full controller port.

Freeze a separate mobile task, sensing protocol, budgets and paired evaluation.
Analyze mobile results separately from arm results; do not pool success rates
across platforms. This reference is mobile navigation, without an arm. A robot
arm mounted on a moving base would require an additional mobile-manipulation
model and comparator, rather than being implied by this reproduction.
